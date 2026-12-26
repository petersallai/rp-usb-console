//! One line of the console, without a device dependency. Its tests run on the
//! host: `rustc --test --edition 2021 src/line.rs -o <file>`.

use core::fmt::{Result as FmtResult, Write};

/// Size of each USB packet fragment.
const PACKET_SIZE: usize = 64;

/// Capacity (in bytes) of one log line, its line end included.
const LINE_CAPACITY: usize = 384;
const LINE_END: &str = "\r\n";

/// Fixed-size (384 byte) log message buffer with USB packet fragmentation support.
///
/// This struct provides a fixed-size buffer for log messages that can be efficiently
/// transmitted over USB by fragmenting into smaller packets. Messages longer than the
/// buffer capacity are automatically truncated with an ellipsis indicator.
pub struct LogMessage {
    len: usize,
    buf: [u8; LINE_CAPACITY],
}

impl LogMessage {
    /// Create an empty message buffer.
    pub fn new() -> Self {
        Self {
            len: 0,
            buf: [0; LINE_CAPACITY],
        }
    }

    /// Append a string (UTF-8 bytes) truncating if capacity exceeded.
    ///
    /// Room for the line end is kept. If the message would exceed the rest, it
    /// is truncated and its last three bytes are replaced with dots.
    fn push_str(&mut self, s: &str) {
        for &b in s.as_bytes() {
            if self.len >= self.buf.len() - LINE_END.len() {
                self.buf[self.len - 1] = b'.'; // Indicate truncation with ellipsis
                self.buf[self.len - 2] = b'.';
                self.buf[self.len - 3] = b'.';
                break;
            }
            self.buf[self.len] = b;
            self.len += 1;
        }
    }

    /// Closes the line, a truncated one too.
    pub(crate) fn end_line(&mut self) {
        let end = self.len + LINE_END.len();
        self.buf[self.len..end].copy_from_slice(LINE_END.as_bytes());
        self.len = end;
    }

    /// Number of USB packets required to send this message.
    ///
    /// The last one is shorter than 64 bytes, empty if need be: a shorter
    /// packet is what ends a transfer for the host.
    pub fn packet_count(&self) -> usize {
        self.len / PACKET_SIZE + 1
    }

    /// Slice for a specific packet index (0-based) containing that chunk.
    ///
    /// Returns the bytes for the specified packet index. The last packet
    /// may be shorter than `PACKET_SIZE` if the message doesn't divide evenly.
    ///
    pub fn as_packet_bytes(&self, packet_index: usize) -> &[u8] {
        let start = core::cmp::min(packet_index * PACKET_SIZE, self.len);
        let end = core::cmp::min(start + PACKET_SIZE, self.len);
        &self.buf[start..end]
    }
}

impl Write for LogMessage {
    fn write_str(&mut self, s: &str) -> FmtResult {
        self.push_str(s);
        Ok(())
    }
}

/// Whether a line may be formatted and queued now, with `free` slots in the
/// queue. The number of lost lines takes a slot of its own, and never the last
/// one: it would push out the line that follows it, again and again.
pub(crate) fn has_room(free: usize, lost: u32) -> bool {
    free > usize::from(lost > 0)
}

/// Capacity (in bytes) of the log prefix.
pub const LOG_PREFIX_CAPACITY: usize = 16;

/// The short text in front of every line's text.
#[derive(Clone, Copy)]
pub(crate) struct LogPrefix {
    len: usize,
    buf: [u8; LOG_PREFIX_CAPACITY],
}

impl LogPrefix {
    pub(crate) const fn new() -> Self {
        Self {
            len: 0,
            buf: [0; LOG_PREFIX_CAPACITY],
        }
    }

    pub(crate) fn as_str(&self) -> &str {
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }
}

impl Write for LogPrefix {
    /// Takes whole characters while they fit, then refuses the rest.
    fn write_str(&mut self, s: &str) -> FmtResult {
        for c in s.chars() {
            let end = self.len + c.len_utf8();
            let room = self.buf.get_mut(self.len..end).ok_or(core::fmt::Error)?;
            c.encode_utf8(room);
            self.len = end;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(text: &str) -> LogMessage {
        let mut message = LogMessage::new();
        write!(message, "{text}").unwrap();
        message.end_line();
        message
    }

    fn text(message: &LogMessage) -> String {
        let bytes: Vec<u8> = (0..message.packet_count())
            .flat_map(|i| message.as_packet_bytes(i).to_vec())
            .collect();
        String::from_utf8(bytes).unwrap()
    }

    #[test]
    fn a_prefix_is_kept_whole_or_cut_at_a_character() {
        let prefix = |text: &str| {
            let mut prefix = LogPrefix::new();
            let _ = write!(prefix, "{text}");
            prefix.as_str().to_string()
        };
        assert_eq!(prefix(""), "");
        assert_eq!(prefix("[4294967295] "), "[4294967295] ");
        assert_eq!(prefix("0123456789abcdefg"), "0123456789abcdef");
        assert_eq!(prefix("0123456789abcdeé"), "0123456789abcde");
    }

    #[test]
    fn a_line_that_fits_is_whole() {
        for len in [0, 1, 62, 64, 255, 382] {
            let short = "x".repeat(len);
            assert_eq!(text(&line(&short)), format!("{short}\r\n"));
        }
    }

    #[test]
    fn a_cut_line_shows_it_and_keeps_its_line_end() {
        for len in [383, 384, 1000] {
            let cut = text(&line(&"x".repeat(len)));
            assert_eq!(cut, format!("{}...\r\n", "x".repeat(379)));
        }
    }

    #[test]
    fn the_last_packet_is_a_short_one() {
        for len in [0, 61, 62, 63, 126, 382, 1000] {
            let message = line(&"x".repeat(len));
            let last = message.packet_count() - 1;
            assert!(message.as_packet_bytes(last).len() < PACKET_SIZE, "{len}");
            assert!((0..last).all(|i| message.as_packet_bytes(i).len() == PACKET_SIZE));
        }
    }

    /// A full queue that frees one slot between two lines: every notice is
    /// followed by a line, and every line is queued or counted.
    #[test]
    fn a_notice_never_takes_the_last_slot() {
        let (mut free, mut lost, mut stated, mut lines, mut notices) = (0, 0, 0, 0, 0);
        for _ in 0..100 {
            if has_room(free, lost) {
                if lost > 0 {
                    free -= 1;
                    notices += 1;
                    stated += core::mem::take(&mut lost);
                }
                free -= 1;
                lines += 1;
            } else {
                lost += 1;
            }
            free += 1;
        }
        assert_eq!(lines + stated + lost, 100);
        assert!(
            lines >= notices && lines >= 33,
            "{lines} lines, {notices} notices"
        );
        assert!(has_room(1, 0) && !has_room(0, 0));
    }

    #[test]
    fn a_cut_line_stays_cut_when_more_is_written() {
        let mut message = LogMessage::new();
        write!(message, "{}", "x".repeat(400)).unwrap();
        write!(message, "tail").unwrap();
        message.end_line();
        assert_eq!(text(&message), format!("{}...\r\n", "x".repeat(379)));
    }
}
