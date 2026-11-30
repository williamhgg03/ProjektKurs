// Melody extraction: audio samples -> a list of notes [[hz, ms], ...] (0 Hz = rest) the robot's
// buzzer can play. It follows the main pitch over time, so it works best for a single voice or
// instrument; chords and drums come out as the loudest pitch or as rests.
//
//   1. frames of 512 samples (46 ms at 11025 Hz), every 256 samples (23 ms)
//   2. quiet frames (below `gate` x the loudest frame's RMS) are rests
//   3. pitch per frame by YIN (de Cheveigné & Kawahara 2002), 80..2000 Hz; no clear pitch = rest
//   4. rounded to the nearest semitone, then a 5-frame median removes single-frame glitches
//   5. equal neighbours merge into notes; notes shorter than `minNoteMs` and rests shorter than
//      `minRestMs` are absorbed by the note before them; leading and trailing rests are dropped
//   6. shifted by `octaveShift`, folded by octaves into lowHz..highHz (what the buzzer plays
//      well), notes over maxNoteMs split, at most maxNotes
//
// Used by piano.html in the browser (global `Pitch`) and by node for testing (module.exports).

(function (root) {
  'use strict';

  const DEFAULTS = {
    frame: 512,
    hop: 256,
    minHz: 80,
    maxHz: 2000,
    yinThreshold: 0.15,
    gate: 0.08,
    median: 5,
    minNoteMs: 60,
    minRestMs: 40,
    octaveShift: 0,
    lowHz: 130,
    highHz: 4000,
    maxNoteMs: 10000,
    maxNotes: 4000,
  };

  const REST = -1;

  /** Fundamental frequency of x[start..start+frame] by YIN, or 0 if there is no clear pitch. */
  function yin(x, start, frame, rate, o, d) {
    const tauMin = Math.max(2, Math.floor(rate / o.maxHz));
    const tauMax = Math.min(Math.ceil(rate / o.minHz), Math.floor(frame / 2));
    const w = frame - tauMax;
    // Difference function
    for (let tau = 1; tau <= tauMax; tau++) {
      let sum = 0;
      for (let j = 0; j < w; j++) {
        const diff = x[start + j] - x[start + j + tau];
        sum += diff * diff;
      }
      d[tau] = sum;
    }
    // Cumulative mean normalised difference
    d[0] = 1;
    let running = 0;
    for (let tau = 1; tau <= tauMax; tau++) {
      running += d[tau];
      d[tau] = running > 0 ? (d[tau] * tau) / running : 1;
    }
    // First dip below the threshold, then down to its local minimum
    let tau = tauMin;
    while (tau <= tauMax && d[tau] >= o.yinThreshold) tau++;
    if (tau > tauMax) return 0;
    while (tau + 1 <= tauMax && d[tau + 1] < d[tau]) tau++;
    // Parabolic interpolation around the minimum
    let better = tau;
    if (tau > 1 && tau < tauMax) {
      const a = d[tau - 1], b = d[tau], c = d[tau + 1];
      const denom = a + c - 2 * b;
      if (denom > 0) better = tau + (a - c) / (2 * denom);
    }
    return rate / better;
  }

  function hzToMidi(hz) {
    return 69 + 12 * Math.log2(hz / 440);
  }

  function midiToHz(midi) {
    return 440 * Math.pow(2, (midi - 69) / 12);
  }

  const NAMES = ['C', 'C#', 'D', 'D#', 'E', 'F', 'F#', 'G', 'G#', 'A', 'A#', 'B'];
  function noteName(midi) {
    return NAMES[((midi % 12) + 12) % 12] + (Math.floor(midi / 12) - 1);
  }

  function medianFilter(values, size) {
    if (size <= 1) return values.slice();
    const half = Math.floor(size / 2);
    const out = new Array(values.length);
    const win = [];
    for (let i = 0; i < values.length; i++) {
      win.length = 0;
      for (let j = Math.max(0, i - half); j <= Math.min(values.length - 1, i + half); j++) win.push(values[j]);
      win.sort((a, b) => a - b);
      out[i] = win[Math.floor(win.length / 2)];
    }
    return out;
  }

  /**
   * Notes from mono samples. Returns {notes: [[hz, ms], ...], midi: per-frame semitone or -1,
   * frameMs, truncated}. `progress(fraction)` is called (and awaited) now and then, so a page
   * stays responsive.
   */
  async function melodyFromSamples(x, rate, options, progress) {
    const o = Object.assign({}, DEFAULTS, options || {});
    const frames = Math.max(0, Math.floor((x.length - o.frame) / o.hop) + 1);
    const frameMs = (o.hop / rate) * 1000;

    // Loudness per frame
    const rms = new Float32Array(frames);
    let peak = 0;
    for (let f = 0; f < frames; f++) {
      let sum = 0;
      const s = f * o.hop;
      for (let j = 0; j < o.frame; j++) sum += x[s + j] * x[s + j];
      rms[f] = Math.sqrt(sum / o.frame);
      peak = Math.max(peak, rms[f]);
    }

    // Pitch per frame
    const raw = new Array(frames);
    const d = new Float64Array(o.frame);
    for (let f = 0; f < frames; f++) {
      if (peak === 0 || rms[f] < o.gate * peak) {
        raw[f] = REST;
      } else {
        const hz = yin(x, f * o.hop, o.frame, rate, o, d);
        raw[f] = hz > 0 ? Math.round(hzToMidi(hz)) : REST;
      }
      if (progress && f % 500 === 499) await progress(f / frames);
    }
    const midi = medianFilter(raw, o.median);

    // Runs of equal frames
    const runs = [];
    for (const m of midi) {
      const last = runs[runs.length - 1];
      if (last && last.midi === m) last.ms += frameMs;
      else runs.push({ midi: m, ms: frameMs });
    }
    // Absorb short notes and rests into the one before
    const merged = [];
    for (const r of runs) {
      const last = merged[merged.length - 1];
      const short = r.midi === REST ? r.ms < o.minRestMs : r.ms < o.minNoteMs;
      if (last && (short || last.midi === r.midi)) last.ms += r.ms;
      else merged.push({ midi: r.midi, ms: r.ms });
    }
    while (merged.length && merged[0].midi === REST) merged.shift();
    while (merged.length && merged[merged.length - 1].midi === REST) merged.pop();

    // To buzzer notes
    const notes = [];
    let truncated = false;
    for (const n of merged) {
      let hz = 0;
      if (n.midi !== REST) {
        hz = midiToHz(n.midi) * Math.pow(2, o.octaveShift);
        while (hz < o.lowHz) hz *= 2;
        while (hz > o.highHz) hz /= 2;
        hz = Math.round(hz);
      }
      let ms = Math.round(n.ms);
      while (ms > 0) {
        if (notes.length >= o.maxNotes) {
          truncated = true;
          break;
        }
        const part = Math.min(ms, o.maxNoteMs);
        notes.push([hz, part]);
        ms -= part;
      }
      if (truncated) break;
    }
    if (progress) await progress(1);
    return { notes, midi, frameMs, truncated };
  }

  const api = { DEFAULTS, yin, hzToMidi, midiToHz, noteName, medianFilter, melodyFromSamples };
  if (typeof module !== 'undefined' && module.exports) module.exports = api;
  else root.Pitch = api;
})(this);
