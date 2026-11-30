// What the buzzer should sound right now: status tunes, melodies and live piano notes, in one
// state machine (buzzer.rs owns the hardware and feeds this).
//
// Priority, highest first:
//   1. alarm tune (Fault, Fallen): cuts off the melody and the live note
//   2. other status tunes: wait until the music is idle, see `ready_for_signal`
//   3. melody: plays its notes back to back
//   4. live note from the piano page
//
// Live notes come with the time the key was pressed (the page's clock), and arrive after a
// network delay that varies. To keep the rhythm, each is played at `t_ms + offset`:
//   - the offset is set on the first note after `resync_ms` of quiet, to local time - t_ms plus
//     `jitter_ms` of slack
//   - a note that would already be late plays at once, and the offset grows by the lateness so
//     the notes after it keep their spacing
//   - a note `resync_ms` or more in the future means the clock changed (another page): resync
// A live note left on for `max_note_ms` turns off, in case the page closed mid-note.
//
// Pure, no crate imports: test on the host with
//   rustc --edition 2024 --test src/music.rs -o /tmp/music && /tmp/music

use std::borrow::Cow;
use std::collections::VecDeque;

/// (Hz, ms). 0 Hz is a rest.
pub type Note = (u16, u16);

/// From the piano page, via comm::sound.
#[derive(Debug, Clone, PartialEq)]
pub enum Music {
    /// Live keyboard: `hz` from `t_ms` on (page clock), 0 = off.
    Note {
        t_ms: u64,
        hz: u16,
    },
    Melody(Vec<Note>),
    /// Silence the melody and the live note.
    Stop,
}

#[derive(Debug, Clone, Copy)]
pub struct Limits {
    /// Slack added to the network delay of live notes, ms.
    pub jitter_ms: u64,
    /// A live note on for this long turns off, ms.
    pub max_note_ms: u64,
    /// Quiet time after which the live timing starts over, ms.
    pub resync_ms: u64,
    /// Status tunes wait until no live note has come for this long, ms.
    pub idle_ms: u64,
}

/// A list of notes being played, each followed by `gap_ms` of silence.
#[derive(Debug)]
struct Sequence {
    notes: Cow<'static, [Note]>,
    gap_ms: u64,
    index: usize,
    in_gap: bool,
    /// When the current note (or gap) ends, ms.
    until: u64,
}

impl Sequence {
    fn start(notes: Cow<'static, [Note]>, gap_ms: u64, now: u64) -> Option<Self> {
        let first = notes.first()?.1 as u64;
        Some(Self {
            notes,
            gap_ms,
            index: 0,
            in_gap: false,
            until: now + first,
        })
    }

    /// Step to the note sounding at `now`. False when the sequence is over. Steps by the notes'
    /// own lengths, so a late call doesn't stretch the timing.
    fn advance(&mut self, now: u64) -> bool {
        while now >= self.until {
            if !self.in_gap && self.gap_ms > 0 {
                self.in_gap = true;
                self.until += self.gap_ms;
            } else {
                self.index += 1;
                self.in_gap = false;
                match self.notes.get(self.index) {
                    Some(&(_, ms)) => self.until += ms as u64,
                    None => return false,
                }
            }
        }
        true
    }

    fn sound(&self) -> Option<u16> {
        let hz = self.notes[self.index].0;
        (!self.in_gap && hz > 0).then_some(hz)
    }
}

pub struct Sequencer {
    limits: Limits,
    tune: Option<Sequence>,
    melody: Option<Sequence>,
    /// Live notes waiting for their time: (local ms, Hz).
    queue: VecDeque<(u64, u16)>,
    /// The live note sounding (0 = none) and since when.
    live_hz: u16,
    live_since: u64,
    /// Local time minus page time, ms.
    offset: Option<i64>,
    /// Local time the last live note arrived.
    last_live: Option<u64>,
}

impl Sequencer {
    pub fn new(limits: Limits) -> Self {
        Self {
            limits,
            tune: None,
            melody: None,
            queue: VecDeque::new(),
            live_hz: 0,
            live_since: 0,
            offset: None,
            last_live: None,
        }
    }

    /// Play a status tune now, ending whatever tune was playing. Notes get `gap_ms` of silence
    /// after them, so repeated notes are heard separately.
    pub fn tune(&mut self, notes: &'static [Note], gap_ms: u64, now: u64) {
        self.tune = Sequence::start(Cow::Borrowed(notes), gap_ms, now);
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
            && self.live_hz == 0
            && self.queue.is_empty()
            && self
                .last_live
                .is_none_or(|t| now.saturating_sub(t) >= self.limits.idle_ms)
    }

    pub fn music(&mut self, music: Music, now: u64) {
        match music {
            Music::Note { t_ms, hz } => self.live(t_ms, hz, now),
            Music::Melody(notes) => {
                self.silence();
                self.melody = Sequence::start(Cow::Owned(notes), 0, now);
            }
            Music::Stop => self.silence(),
        }
    }

    fn silence(&mut self) {
        self.melody = None;
        self.queue.clear();
        self.live_hz = 0;
    }

    fn live(&mut self, t_ms: u64, hz: u16, now: u64) {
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
        self.queue.push_back((at as u64, hz));
    }

    /// The frequency to sound at `now` (None = silent) and when that can next change.
    pub fn tick(&mut self, now: u64) -> (Option<u16>, Option<u64>) {
        if self.tune.as_mut().is_some_and(|t| !t.advance(now)) {
            self.tune = None;
        }
        if self.melody.as_mut().is_some_and(|m| !m.advance(now)) {
            self.melody = None;
        }
        while let Some(&(at, hz)) = self.queue.front() {
            if at > now {
                break;
            }
            self.queue.pop_front();
            self.live_hz = hz;
            self.live_since = at;
        }
        let stuck_at = self.live_since + self.limits.max_note_ms;
        if self.live_hz != 0 && now >= stuck_at {
            self.live_hz = 0;
        }

        let sound = match (&self.tune, &self.melody) {
            (Some(t), _) => t.sound(),
            (None, Some(m)) => m.sound(),
            (None, None) => (self.live_hz != 0).then_some(self.live_hz),
        };
        let next = [
            self.tune.as_ref().map(|t| t.until),
            self.melody.as_ref().map(|m| m.until),
            self.queue.front().map(|&(at, _)| at),
            (self.live_hz != 0).then_some(stuck_at),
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
    };

    fn sound(s: &mut Sequencer, now: u64) -> Option<u16> {
        s.tick(now).0
    }

    #[test]
    fn bunched_notes_keep_their_spacing() {
        // A tap (on, off) and the next note, all arriving in one network burst
        let mut s = Sequencer::new(LIMITS);
        for (t, hz) in [(1000, 440), (1100, 0), (1200, 494)] {
            s.music(Music::Note { t_ms: t, hz }, 5000);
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
        s.music(
            Music::Note {
                t_ms: 1000,
                hz: 440,
            },
            5000,
        ); // at 5040
        // 160 ms later than the first one's delay
        s.music(Music::Note { t_ms: 1100, hz: 0 }, 5300); // would be 5140: now
        s.music(
            Music::Note {
                t_ms: 1200,
                hz: 523,
            },
            5310,
        ); // 100 ms after the late one
        assert_eq!(sound(&mut s, 5299), Some(440));
        assert_eq!(sound(&mut s, 5300), None);
        assert_eq!(sound(&mut s, 5399), None);
        assert_eq!(sound(&mut s, 5400), Some(523));
    }

    #[test]
    fn quiet_or_clock_change_resyncs() {
        let mut s = Sequencer::new(LIMITS);
        s.music(
            Music::Note {
                t_ms: 1000,
                hz: 440,
            },
            5000,
        );
        s.music(Music::Note { t_ms: 1100, hz: 0 }, 5100);
        // 3 s of quiet, then a faster network: the new delay counts, not the old one
        s.music(
            Music::Note {
                t_ms: 4200,
                hz: 494,
            },
            8120,
        );
        assert_eq!(sound(&mut s, 8159), None);
        assert_eq!(sound(&mut s, 8160), Some(494));
        // Another page with a clock an hour ahead
        s.music(
            Music::Note {
                t_ms: 3_600_000,
                hz: 523,
            },
            8200,
        );
        assert_eq!(sound(&mut s, 8240), Some(523));
    }

    #[test]
    fn stuck_note_turns_off() {
        let mut s = Sequencer::new(LIMITS);
        s.music(Music::Note { t_ms: 0, hz: 440 }, 0);
        assert_eq!(sound(&mut s, 40), Some(440));
        assert_eq!(s.tick(41).1, Some(10_040));
        assert_eq!(sound(&mut s, 10_039), Some(440));
        assert_eq!(sound(&mut s, 10_040), None);
    }

    #[test]
    fn melody_plays_in_order_and_ends() {
        let mut s = Sequencer::new(LIMITS);
        s.music(Music::Melody(vec![(440, 100), (0, 50), (523, 100)]), 0);
        assert_eq!(sound(&mut s, 0), Some(440));
        assert_eq!(sound(&mut s, 99), Some(440));
        assert_eq!(sound(&mut s, 100), None);
        assert_eq!(sound(&mut s, 150), Some(523));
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
        s.music(Music::Melody(vec![(440, 5000)]), 0);
        s.music(Music::Note { t_ms: 0, hz: 300 }, 10); // takes over from the melody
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
        s.music(Music::Melody(vec![(440, 500)]), 0);
        assert!(!s.ready_for_signal(100));
        s.music(Music::Stop, 200);
        assert!(s.ready_for_signal(200));
        // Live playing: not while a note sounds, nor within idle_ms of the last one
        s.music(Music::Note { t_ms: 0, hz: 440 }, 300);
        s.tick(340);
        assert!(!s.ready_for_signal(340));
        s.music(Music::Note { t_ms: 100, hz: 0 }, 400);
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
