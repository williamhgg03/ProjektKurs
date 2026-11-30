// What the buzzer should sound right now: status tunes, melodies and live piano notes, in one
// state machine (buzzer.rs owns the hardware and feeds this).
//
// Priority, highest first:
//   1. alarm tune (Fault, Fallen): cuts off the melody and the live chord
//   2. other status tunes: wait until the music is idle, see `ready_for_signal`
//   3. melody: plays its steps back to back
//   4. live chord from the piano page
//
// Music comes in chords of up to MAX_VOICES notes. The buzzer makes one tone at a time, so a
// chord is played as an arpeggio: its notes in turn, low to high, `arp_ms` each, starting over
// with every new chord. Fast enough, it is heard as the chord (the "chiptune" chord).
//
// Live chords come with the time the keys changed (the page's clock), and arrive after a
// network delay that varies. To keep the rhythm, each is played at `t_ms + offset`:
//   - the offset is set on the first change after `resync_ms` of quiet, to local time - t_ms
//     plus `jitter_ms` of slack
//   - a change that would already be late plays at once, and the offset grows by the lateness
//     so the changes after it keep their spacing
//   - a change `resync_ms` or more in the future means the clock changed (another page): resync
// A live chord left on for `max_note_ms` turns off, in case the page closed mid-note.
//
// Pure, no crate imports: test on the host with
//   rustc --edition 2024 --test src/music.rs -o /tmp/music && /tmp/music

use std::collections::VecDeque;

/// Most notes sounding at once. The server has the same limit.
pub const MAX_VOICES: usize = 3;

/// Up to MAX_VOICES notes in Hz, sorted low to high, 0 = unused. All 0 is silence.
pub type Chord = [u16; MAX_VOICES];

pub const SILENT: Chord = [0; MAX_VOICES];

/// A chord from any list of Hz: sorted, without repeats or zeros, the lowest MAX_VOICES.
pub fn chord(notes: &[u16]) -> Chord {
    let mut sorted = [u16::MAX; 8];
    let mut n = 0;
    for &hz in notes.iter().filter(|&&hz| hz > 0) {
        if n < sorted.len() && !sorted[..n].contains(&hz) {
            sorted[n] = hz;
            n += 1;
        }
    }
    sorted[..n].sort_unstable();
    let mut out = SILENT;
    for (o, &hz) in out.iter_mut().zip(&sorted[..n]) {
        *o = hz;
    }
    out
}

/// A status tune note: (Hz, ms), 0 Hz is a rest.
pub type Note = (u16, u16);
/// A melody step: (ms, chord).
pub type Step = (u16, Chord);

/// From the piano page, via comm::sound.
#[derive(Debug, Clone, PartialEq)]
pub enum Music {
    /// Live keyboard: the keys held from `t_ms` on (page clock), SILENT = off.
    Note {
        t_ms: u64,
        chord: Chord,
    },
    Melody(Vec<Step>),
    /// Silence the melody and the live chord.
    Stop,
}

#[derive(Debug, Clone, Copy)]
pub struct Limits {
    /// Slack added to the network delay of live notes, ms.
    pub jitter_ms: u64,
    /// A live chord on for this long turns off, ms.
    pub max_note_ms: u64,
    /// Quiet time after which the live timing starts over, ms.
    pub resync_ms: u64,
    /// Status tunes wait until no live note has come for this long, ms.
    pub idle_ms: u64,
    /// Each note of a chord sounds this long in turn, ms.
    pub arp_ms: u64,
}

#[derive(Debug)]
enum Steps {
    Tune(&'static [Note]),
    Melody(Vec<Step>),
}

impl Steps {
    /// Length and chord of step `i`.
    fn get(&self, i: usize) -> Option<(u64, Chord)> {
        match self {
            Steps::Tune(notes) => notes.get(i).map(|&(hz, ms)| (ms as u64, chord(&[hz]))),
            Steps::Melody(steps) => steps.get(i).map(|&(ms, c)| (ms as u64, c)),
        }
    }
}

/// Steps being played, each followed by `gap_ms` of silence.
#[derive(Debug)]
struct Sequence {
    steps: Steps,
    gap_ms: u64,
    index: usize,
    in_gap: bool,
    /// When the current step started and when it (or its gap) ends, ms.
    started: u64,
    until: u64,
}

impl Sequence {
    fn start(steps: Steps, gap_ms: u64, now: u64) -> Option<Self> {
        let (first, _) = steps.get(0)?;
        Some(Self {
            steps,
            gap_ms,
            index: 0,
            in_gap: false,
            started: now,
            until: now + first,
        })
    }

    /// Step to the one sounding at `now`. False when the sequence is over. Steps by their own
    /// lengths, so a late call doesn't stretch the timing.
    fn advance(&mut self, now: u64) -> bool {
        while now >= self.until {
            if !self.in_gap && self.gap_ms > 0 {
                self.in_gap = true;
                self.until += self.gap_ms;
            } else {
                self.index += 1;
                self.in_gap = false;
                match self.steps.get(self.index) {
                    Some((ms, _)) => {
                        self.started = self.until;
                        self.until += ms;
                    }
                    None => return false,
                }
            }
        }
        true
    }

    /// The chord sounding and since when.
    fn sound(&self) -> (Chord, u64) {
        match self.steps.get(self.index) {
            Some((_, c)) if !self.in_gap => (c, self.started),
            _ => (SILENT, self.started),
        }
    }
}

pub struct Sequencer {
    limits: Limits,
    tune: Option<Sequence>,
    melody: Option<Sequence>,
    /// Live chords waiting for their time: (local ms, chord).
    queue: VecDeque<(u64, Chord)>,
    /// The live chord sounding (SILENT = none) and since when.
    live: Chord,
    live_since: u64,
    /// Local time minus page time, ms.
    offset: Option<i64>,
    /// Local time the last live change arrived.
    last_live: Option<u64>,
}

impl Sequencer {
    pub fn new(limits: Limits) -> Self {
        Self {
            limits,
            tune: None,
            melody: None,
            queue: VecDeque::new(),
            live: SILENT,
            live_since: 0,
            offset: None,
            last_live: None,
        }
    }

    /// Play a status tune now, ending whatever tune was playing. Notes get `gap_ms` of silence
    /// after them, so repeated notes are heard separately.
    pub fn tune(&mut self, notes: &'static [Note], gap_ms: u64, now: u64) {
        self.tune = Sequence::start(Steps::Tune(notes), gap_ms, now);
    }

    /// Fault / Fallen: stop the music and play the alarm.
    pub fn alarm(&mut self, notes: &'static [Note], gap_ms: u64, now: u64) {
        self.silence();
        self.tune(notes, gap_ms, now);
    }

    /// Whether a non-alarm status tune may play now: nothing else is sounding and the piano
    /// has been quiet for `idle_ms`.
    pub fn ready_for_signal(&self, now: u64) -> bool {
        self.tune.is_none()
            && self.melody.is_none()
            && self.live == SILENT
            && self.queue.is_empty()
            && self
                .last_live
                .is_none_or(|t| now.saturating_sub(t) >= self.limits.idle_ms)
    }

    pub fn music(&mut self, music: Music, now: u64) {
        match music {
            Music::Note { t_ms, chord } => self.live(t_ms, chord, now),
            Music::Melody(steps) => {
                self.silence();
                self.melody = Sequence::start(Steps::Melody(steps), 0, now);
            }
            Music::Stop => self.silence(),
        }
    }

    fn silence(&mut self) {
        self.melody = None;
        self.queue.clear();
        self.live = SILENT;
    }

    fn live(&mut self, t_ms: u64, chord: Chord, now: u64) {
        // Playing the piano takes over from a melody
        self.melody = None;
        let l = self.limits;
        let quiet = self
            .last_live
            .is_none_or(|t| now.saturating_sub(t) >= l.resync_ms);
        let sync = |t: u64| now as i64 - t as i64 + l.jitter_ms as i64;
        let mut offset = match self.offset {
            Some(o) if !quiet => o,
            _ => sync(t_ms),
        };
        let mut at = t_ms as i64 + offset;
        if at >= (now + l.resync_ms) as i64 {
            offset = sync(t_ms);
            at = t_ms as i64 + offset;
        }
        if at < now as i64 {
            offset += now as i64 - at;
            at = now as i64;
        }
        self.offset = Some(offset);
        self.last_live = Some(now);
        self.queue.push_back((at as u64, chord));
    }

    /// The frequency to sound at `now` (None = silent) and when that can next change.
    pub fn tick(&mut self, now: u64) -> (Option<u16>, Option<u64>) {
        if self.tune.as_mut().is_some_and(|t| !t.advance(now)) {
            self.tune = None;
        }
        if self.melody.as_mut().is_some_and(|m| !m.advance(now)) {
            self.melody = None;
        }
        while let Some(&(at, chord)) = self.queue.front() {
            if at > now {
                break;
            }
            self.queue.pop_front();
            self.live = chord;
            self.live_since = at;
        }
        let stuck_at = self.live_since + self.limits.max_note_ms;
        if self.live != SILENT && now >= stuck_at {
            self.live = SILENT;
        }

        let (chord, since) = match (&self.tune, &self.melody) {
            (Some(t), _) => t.sound(),
            (None, Some(m)) => m.sound(),
            (None, None) => (self.live, self.live_since),
        };
        // The arpeggio: which of the chord's notes is due, and when the next one is
        let voices = chord.iter().take_while(|&&hz| hz > 0).count();
        let (sound, arp_next) = match voices {
            0 => (None, None),
            1 => (Some(chord[0]), None),
            n => {
                let arp = self.limits.arp_ms.max(1);
                let turn = now.saturating_sub(since) / arp;
                (
                    Some(chord[turn as usize % n]),
                    Some(since + (turn + 1) * arp),
                )
            }
        };
        let next = [
            self.tune.as_ref().map(|t| t.until),
            self.melody.as_ref().map(|m| m.until),
            self.queue.front().map(|&(at, _)| at),
            (self.live != SILENT).then_some(stuck_at),
            arp_next,
        ]
        .into_iter()
        .flatten()
        .min();
        (sound, next)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LIMITS: Limits = Limits {
        jitter_ms: 40,
        max_note_ms: 10_000,
        resync_ms: 2000,
        idle_ms: 1000,
        arp_ms: 20,
    };

    fn sound(s: &mut Sequencer, now: u64) -> Option<u16> {
        s.tick(now).0
    }

    fn note(t_ms: u64, hz: &[u16]) -> Music {
        Music::Note {
            t_ms,
            chord: chord(hz),
        }
    }

    #[test]
    fn chords_are_sorted_and_capped() {
        assert_eq!(chord(&[]), SILENT);
        assert_eq!(chord(&[0]), SILENT);
        assert_eq!(chord(&[392, 262, 330]), [262, 330, 392]);
        assert_eq!(chord(&[440, 440, 0, 220]), [220, 440, 0]);
        assert_eq!(chord(&[523, 392, 330, 262]), [262, 330, 392]);
    }

    #[test]
    fn bunched_notes_keep_their_spacing() {
        // A tap (on, off) and the next note, all arriving in one network burst
        let mut s = Sequencer::new(LIMITS);
        for (t, hz) in [(1000, &[440][..]), (1100, &[]), (1200, &[494])] {
            s.music(note(t, hz), 5000);
        }
        assert_eq!(sound(&mut s, 5039), None);
        assert_eq!(sound(&mut s, 5040), Some(440));
        assert_eq!(s.tick(5100).1, Some(5140));
        assert_eq!(sound(&mut s, 5140), None);
        assert_eq!(sound(&mut s, 5240), Some(494));
    }

    #[test]
    fn late_note_plays_at_once_and_keeps_later_spacing() {
        let mut s = Sequencer::new(LIMITS);
        s.music(note(1000, &[440]), 5000); // at 5040
        // 160 ms later than the first one's delay
        s.music(note(1100, &[]), 5300); // would be 5140: now
        s.music(note(1200, &[523]), 5310); // 100 ms after the late one
        assert_eq!(sound(&mut s, 5299), Some(440));
        assert_eq!(sound(&mut s, 5300), None);
        assert_eq!(sound(&mut s, 5399), None);
        assert_eq!(sound(&mut s, 5400), Some(523));
    }

    #[test]
    fn quiet_or_clock_change_resyncs() {
        let mut s = Sequencer::new(LIMITS);
        s.music(note(1000, &[440]), 5000);
        s.music(note(1100, &[]), 5100);
        // 3 s of quiet, then a faster network: the new delay counts, not the old one
        s.music(note(4200, &[494]), 8120);
        assert_eq!(sound(&mut s, 8159), None);
        assert_eq!(sound(&mut s, 8160), Some(494));
        // Another page with a clock an hour ahead
        s.music(note(3_600_000, &[523]), 8200);
        assert_eq!(sound(&mut s, 8240), Some(523));
    }

    #[test]
    fn stuck_note_turns_off() {
        let mut s = Sequencer::new(LIMITS);
        s.music(note(0, &[440]), 0);
        assert_eq!(sound(&mut s, 40), Some(440));
        assert_eq!(s.tick(41).1, Some(10_040));
        assert_eq!(sound(&mut s, 10_039), Some(440));
        assert_eq!(sound(&mut s, 10_040), None);
    }

    #[test]
    fn live_chord_arpeggiates() {
        let mut s = Sequencer::new(LIMITS);
        s.music(note(0, &[392, 262, 330]), 0); // from 40
        assert_eq!(sound(&mut s, 40), Some(262));
        assert_eq!(s.tick(45), (Some(262), Some(60)));
        assert_eq!(sound(&mut s, 60), Some(330));
        assert_eq!(sound(&mut s, 80), Some(392));
        assert_eq!(sound(&mut s, 100), Some(262));
        // A key released: the cycle starts over on the new chord
        s.music(note(70, &[262, 392]), 100); // at 110
        assert_eq!(sound(&mut s, 110), Some(262));
        assert_eq!(sound(&mut s, 130), Some(392));
        assert_eq!(sound(&mut s, 150), Some(262));
    }

    #[test]
    fn melody_plays_in_order_and_ends() {
        let mut s = Sequencer::new(LIMITS);
        s.music(
            Music::Melody(vec![
                (100, chord(&[440])),
                (50, SILENT),
                (100, chord(&[523, 262])),
            ]),
            0,
        );
        assert_eq!(sound(&mut s, 0), Some(440));
        assert_eq!(sound(&mut s, 99), Some(440));
        assert_eq!(sound(&mut s, 100), None);
        // The chord step's arpeggio starts at the step, low note first
        assert_eq!(sound(&mut s, 150), Some(262));
        assert_eq!(sound(&mut s, 170), Some(523));
        assert_eq!(sound(&mut s, 190), Some(262));
        // A late tick doesn't stretch it: still over at 250
        assert_eq!(sound(&mut s, 260), None);
        assert!(s.ready_for_signal(260));
    }

    #[test]
    fn tune_gaps_separate_repeated_notes() {
        static BEEP_BEEP: [Note; 2] = [(880, 80), (880, 80)];
        let mut s = Sequencer::new(LIMITS);
        s.tune(&BEEP_BEEP, 15, 0);
        assert_eq!(sound(&mut s, 79), Some(880));
        assert_eq!(sound(&mut s, 80), None);
        assert_eq!(sound(&mut s, 95), Some(880));
        assert_eq!(sound(&mut s, 175), None);
        assert_eq!(sound(&mut s, 190), None);
        assert!(s.ready_for_signal(190));
    }

    #[test]
    fn alarm_cuts_off_the_music() {
        static ALARM: [Note; 1] = [(587, 150)];
        let mut s = Sequencer::new(LIMITS);
        s.music(Music::Melody(vec![(5000, chord(&[440]))]), 0);
        s.music(note(0, &[300]), 10); // takes over from the melody
        assert_eq!(sound(&mut s, 100), Some(300));
        s.alarm(&ALARM, 15, 200);
        assert_eq!(sound(&mut s, 200), Some(587));
        // After the alarm: silence, the live note is gone
        assert_eq!(sound(&mut s, 400), None);
    }

    #[test]
    fn signals_wait_for_the_music() {
        static TUNE: [Note; 1] = [(1000, 100)];
        let mut s = Sequencer::new(LIMITS);
        assert!(s.ready_for_signal(0));
        s.music(Music::Melody(vec![(500, chord(&[440]))]), 0);
        assert!(!s.ready_for_signal(100));
        s.music(Music::Stop, 200);
        assert!(s.ready_for_signal(200));
        // Live playing: not while a note sounds, nor within idle_ms of the last change
        s.music(note(0, &[440]), 300);
        s.tick(340);
        assert!(!s.ready_for_signal(340));
        s.music(note(100, &[]), 400);
        s.tick(440);
        assert!(!s.ready_for_signal(1399));
        assert!(s.ready_for_signal(1400));
        // A tune blocks other tunes until it is over
        s.tune(&TUNE, 15, 1400);
        s.tick(1450);
        assert!(!s.ready_for_signal(1450));
        s.tick(1515);
        assert!(s.ready_for_signal(1515));
    }
}
