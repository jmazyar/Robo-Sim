//! Sound from a robot's microphone.

/// Sound of one channel: 16-bit samples.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Audio {
    /// Samples per second.
    pub rate: u32,
    pub samples: Vec<i16>,
}

/// More is not kept, in seconds.
const MOST_SECONDS: usize = 60;

impl Audio {
    /// Samples per second, unless the microphone tells otherwise.
    pub const RATE: u32 = 16_000;

    /// Sound as audio_capture sends it with `format:=wave`: 16-bit samples,
    /// little endian, the channels one after the other. Only the first
    /// channel is kept.
    pub fn from_s16le(bytes: &[u8], rate: u32, channels: u8) -> Self {
        let frame = 2 * usize::from(channels.max(1));
        let samples = bytes
            .chunks_exact(frame)
            .map(|f| i16::from_le_bytes([f[0], f[1]]))
            .collect();
        Self { rate, samples }
    }

    /// Adds `more` at the end, and keeps the last minute. Sound at another
    /// rate starts over.
    pub fn add(&mut self, more: Audio) {
        if more.rate == self.rate {
            self.samples.extend(more.samples);
        } else {
            *self = more;
        }
        let most = self.rate as usize * MOST_SECONDS;
        let extra = self.samples.len().saturating_sub(most);
        self.samples.drain(..extra);
    }

    /// Adds `more` to what `heard` has, or starts it.
    pub fn gather(heard: &mut Option<Audio>, more: Audio) {
        *heard = Some(match heard.take() {
            Some(mut sound) => {
                sound.add(more);
                sound
            }
            None => more,
        });
    }
}

/// The sound in a piece of audio_capture's `wave` format: the first piece
/// starts with the header of a WAV file, which is left out.
pub(crate) fn wave_data(data: &[u8]) -> &[u8] {
    if !data.starts_with(b"RIFF") || data.get(8..12) != Some(b"WAVE".as_slice()) {
        return data;
    }
    let mut at = 12;
    while let Some(head) = data.get(at..).and_then(|rest| rest.get(..8)) {
        if head.starts_with(b"data") {
            return &data[at + 8..];
        }
        let size = u32::from_le_bytes([head[4], head[5], head[6], head[7]]) as usize;
        // Parts of a WAV file have an even size.
        at = at.saturating_add(8 + size + size % 2);
    }
    &[]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keeps_the_first_channel_after_the_header() {
        let mut wave = b"RIFF\0\0\0\0WAVEfmt \x02\0\0\0abdata\0\0\0\0".to_vec();
        // Two channels: 1 and -1, then 2 and -2.
        for s in [1i16, -1, 2, -2] {
            wave.extend(s.to_le_bytes());
        }
        let sound = wave_data(&wave);
        assert_eq!(sound.len(), 8);
        let audio = Audio::from_s16le(sound, 8000, 2);
        assert_eq!(audio.samples, [1i16, 2]);
        // Later pieces have no header.
        assert_eq!(wave_data(&[1, 2]), [1u8, 2]);
        assert!(wave_data(b"RIFF\0\0\0\0WAVE").is_empty());
    }

    #[test]
    fn sound_is_gathered_up_to_a_minute() {
        let mut heard = None;
        let piece = |rate, n| Audio {
            rate,
            samples: vec![1; n],
        };
        Audio::gather(&mut heard, piece(10, 400));
        Audio::gather(&mut heard, piece(10, 400));
        assert_eq!(heard.as_ref().map(|a| a.samples.len()), Some(600));
        Audio::gather(&mut heard, piece(20, 5));
        assert_eq!(heard, Some(piece(20, 5)));
    }
}
