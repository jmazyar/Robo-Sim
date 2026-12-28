//! The Program window's editor: Python in colour, the line of an error
//! marked, and the robot's commands to insert.

use bevy_egui::egui;
use egui::text::{LayoutJob, TextFormat};
use egui::{Color32, FontId};

/// Commands to insert, with what they do.
pub const COMMANDS: [(&str, &str); 20] = [
    (
        "robot.go_to(\"Kitchen\")",
        "Goes to a place of the scene, or to a thing it sees",
    ),
    (
        "robot.navigate_to(1.0, 2.0)",
        "Goes to x, y in metres, around obstacles",
    ),
    (
        "sim.run_until_done(60)",
        "Waits until it is there, at most 60 s: True if it got there",
    ),
    (
        "robot.drive(forward=0.3, turn=0.0)",
        "Drives at these speeds, until told otherwise",
    ),
    ("robot.stop()", "Stops"),
    ("sim.step(1.0)", "Lets one second pass"),
    (
        "robot.see(name=\"crate\")",
        "The things the camera sees, the nearest first",
    ),
    (
        "robosim.find(sim, \"crate\")",
        "Looks around and in the places, and goes to the thing",
    ),
    (
        "robot.find(\"crate\")",
        "Turns on the spot until the camera sees one",
    ),
    (
        "robot.lidar().nearest()",
        "How far the nearest thing is, by the laser, in metres",
    ),
    ("robot.position", "Where it is: x, y and z in metres"),
    ("robot.say(\"Hello\")", "Says it out loud"),
    ("robot.listen(5)", "The words that it heard in 5 seconds"),
    (
        "robot.on(\"bumped\", handler)",
        "Calls handler(robot) when it bumps into something",
    ),
    (
        "robot.plot(distance=0.5)",
        "Draws the value in the Graphs window, as it runs",
    ),
    (
        "robot.move_tool(0.5, 0.0, 0.3)",
        "An arm: moves its tool to x, y and z",
    ),
    (
        "robot.grip()",
        "An arm: closes the gripper. grip(close=False) opens it",
    ),
    (
        "robot.use_tool(\"pen\")",
        "An arm: fits another of its tools, by its name",
    ),
    (
        "robot.tool_on()",
        "An arm: turns its tool on: grips, sucks, draws or welds",
    ),
    ("robot.tool_off()", "An arm: turns its tool off"),
];

const KEYWORDS: [&str; 33] = [
    "False", "None", "True", "and", "as", "assert", "async", "await", "break", "class", "continue",
    "def", "del", "elif", "else", "except", "finally", "for", "from", "global", "if", "import",
    "in", "is", "lambda", "nonlocal", "not", "or", "pass", "raise", "return", "try", "while",
];

/// The names that the robot's commands start with.
const ROBOT: [&str; 4] = ["robot", "sim", "robosim", "self"];

struct Colours {
    plain: Color32,
    keyword: Color32,
    robot: Color32,
    text: Color32,
    number: Color32,
    note: Color32,
    error: Color32,
}

impl Colours {
    fn new(dark: bool) -> Self {
        let rgb = Color32::from_rgb;
        if dark {
            Self {
                plain: rgb(220, 220, 220),
                keyword: rgb(200, 150, 255),
                robot: rgb(110, 200, 230),
                text: rgb(160, 220, 130),
                number: rgb(240, 190, 110),
                note: rgb(130, 130, 130),
                error: Color32::from_rgba_unmultiplied(220, 60, 60, 70),
            }
        } else {
            Self {
                plain: rgb(30, 30, 30),
                keyword: rgb(140, 40, 200),
                robot: rgb(0, 110, 160),
                text: rgb(40, 130, 30),
                number: rgb(180, 90, 0),
                note: rgb(120, 120, 120),
                error: Color32::from_rgba_unmultiplied(230, 60, 60, 60),
            }
        }
    }
}

/// What the text is in colour, with `error_line` (from 1) marked.
pub fn layout(text: &str, dark: bool, error_line: Option<usize>) -> LayoutJob {
    let colours = Colours::new(dark);
    let font = FontId::monospace(13.0);
    let mut job = LayoutJob::default();
    let mut add = |part: &str, colour: Color32, line: usize| {
        let mut format = TextFormat::simple(font.clone(), colour);
        if error_line == Some(line) {
            format.background = colours.error;
        }
        job.append(part, 0.0, format);
    };
    let (mut line, mut rest) = (1, text);
    // Inside a """ or ''' text that goes on over lines.
    let mut long: Option<&str> = None;
    while let Some(c) = rest.chars().next() {
        let (len, colour) = if let Some(quotes) = long {
            match rest.find(quotes) {
                Some(end) => {
                    long = None;
                    (end + 3, colours.text)
                }
                None => (rest.len(), colours.text),
            }
        } else if c == '#' {
            (rest.find('\n').unwrap_or(rest.len()), colours.note)
        } else if rest.starts_with("\"\"\"") || rest.starts_with("'''") {
            let quotes = &rest[..3];
            match rest[3..].find(quotes) {
                Some(end) => (end + 6, colours.text),
                None => {
                    long = Some(quotes);
                    (3, colours.text)
                }
            }
        } else if c == '"' || c == '\'' {
            (quoted(rest, c), colours.text)
        } else if c.is_ascii_digit() {
            let end = rest.find(|c| !in_number(c));
            (end.unwrap_or(rest.len()), colours.number)
        } else if c.is_alphabetic() || c == '_' {
            let end = rest.find(|c: char| !c.is_alphanumeric() && c != '_');
            let word = &rest[..end.unwrap_or(rest.len())];
            let colour = if KEYWORDS.contains(&word) {
                colours.keyword
            } else if ROBOT.contains(&word) {
                colours.robot
            } else {
                colours.plain
            };
            (word.len(), colour)
        } else {
            (c.len_utf8(), colours.plain)
        };
        // Line by line, so that the error's line can be marked.
        for (i, part) in rest[..len].split('\n').enumerate() {
            if i > 0 {
                add("\n", colour, line);
                line += 1;
            }
            if !part.is_empty() {
                add(part, colour, line);
            }
        }
        rest = &rest[len..];
    }
    job
}

/// Whether `c` can be part of a number, such as 1_000, 0.5 or 0x1f.
fn in_number(c: char) -> bool {
    c.is_ascii_alphanumeric() || c == '.' || c == '_'
}

/// How long the text in quotes at the start of `rest` is, quotes and all. It
/// ends at the line's end if the quote does not close.
fn quoted(rest: &str, quote: char) -> usize {
    let mut escaped = false;
    for (i, c) in rest.char_indices().skip(1) {
        match c {
            '\n' => return i,
            _ if escaped => escaped = false,
            '\\' => escaped = true,
            _ if c == quote => return i + 1,
            _ => {}
        }
    }
    rest.len()
}

/// The line of the program where Python stopped with an error, from what it
/// printed: the last `File "…name", line N` of the program's file.
pub fn error_line<'a>(printed: impl Iterator<Item = &'a String>, name: &str) -> Option<usize> {
    let mut found = None;
    for text in printed {
        let Some((file, rest)) = text.trim_start().split_once("\", line ") else {
            continue;
        };
        if !file.starts_with("File \"") || !file.ends_with(name) {
            continue;
        }
        let digits: String = rest.chars().take_while(char::is_ascii_digit).collect();
        found = digits.parse().ok().or(found);
    }
    found
}

/// The byte where the `n`th character of `text` begins.
pub fn byte_at(text: &str, n: usize) -> usize {
    text.char_indices().nth(n).map_or(text.len(), |(i, _)| i)
}

/// The character that `line` (from 1) of `text` starts with, or the end.
pub fn line_start(text: &str, line: usize) -> usize {
    let mut n = 0;
    for (i, this) in text.split('\n').enumerate() {
        if i + 1 == line {
            return n;
        }
        n += this.chars().count() + 1;
    }
    text.chars().count()
}

/// The line, from 1, that the `n`th character of `text` is in.
pub fn line_at(text: &str, n: usize) -> usize {
    1 + text[..byte_at(text, n)].matches('\n').count()
}

/// How far Tab indents, in spaces, as Python's own style has it.
const INDENT: usize = 4;

/// The text after a key in the editor, and the selection in it, in
/// characters: from `start` to `end`.
#[derive(Debug, PartialEq)]
pub struct Edit {
    pub text: String,
    pub start: usize,
    pub end: usize,
}

/// The first and the last line (from 1) that the characters from `start`
/// to `end` touch. A selection that ends at a line's start leaves that line
/// out.
fn touched(text: &str, start: usize, end: usize) -> (usize, usize) {
    let first = line_at(text, start);
    let last = line_at(text, end);
    if end > start && last > first && line_start(text, last) == end {
        (first, last - 1)
    } else {
        (first, last)
    }
}

/// Tab: spaces up to the next step of four at the cursor, or with a
/// selection, four spaces before each line of it.
pub fn indent(text: &str, start: usize, end: usize) -> Edit {
    let (start, end) = (start.min(end), start.max(end));
    if start == end {
        let column = start - line_start(text, line_at(text, start));
        let spaces = " ".repeat(INDENT - column % INDENT);
        let mut out = text.to_owned();
        out.insert_str(byte_at(text, start), &spaces);
        let at = start + spaces.len();
        return Edit {
            text: out,
            start: at,
            end: at,
        };
    }
    let (first, last) = touched(text, start, end);
    let mut out = String::with_capacity(text.len() + INDENT * (last - first + 1));
    for (i, line) in text.split('\n').enumerate() {
        if i > 0 {
            out.push('\n');
        }
        if (first..=last).contains(&(i + 1)) {
            out.push_str(&" ".repeat(INDENT));
        }
        out.push_str(line);
    }
    Edit {
        text: out,
        start: start + INDENT,
        end: end + INDENT * (last - first + 1),
    }
}

/// Shift+Tab: up to four spaces less at the start of the cursor's line, or
/// of each line of the selection.
pub fn outdent(text: &str, start: usize, end: usize) -> Edit {
    let (start, end) = (start.min(end), start.max(end));
    let (first, last) = touched(text, start, end);
    let mut out = String::with_capacity(text.len());
    // Where the line begins, in characters, and how many went before the
    // selection's ends.
    let (mut begins, mut before_start, mut before_end) = (0, 0, 0);
    for (i, line) in text.split('\n').enumerate() {
        if i > 0 {
            out.push('\n');
        }
        let cut = if (first..=last).contains(&(i + 1)) {
            line.chars().take(INDENT).take_while(|c| *c == ' ').count()
        } else {
            0
        };
        let gone = |at: usize| at.saturating_sub(begins).min(cut);
        before_start += gone(start);
        before_end += gone(end);
        // The spaces are a byte each.
        out.push_str(&line[cut..]);
        begins += line.chars().count() + 1;
    }
    Edit {
        text: out,
        start: start - before_start,
        end: end - before_end,
    }
}

/// Enter: a new line as far in as the cursor's line, and four spaces more
/// after a line that ends in a colon, as `if`, `for` and `def` do. It takes
/// the place of a selection.
pub fn new_line(text: &str, start: usize, end: usize) -> Edit {
    let (start, end) = (start.min(end), start.max(end));
    let (from, to) = (byte_at(text, start), byte_at(text, end));
    let begins = text[..from].rfind('\n').map_or(0, |i| i + 1);
    let before = &text[begins..from];
    let mut insert = String::from("\n");
    insert.extend(before.chars().take_while(|c| *c == ' ' || *c == '\t'));
    if before.trim_end().ends_with(':') {
        insert.push_str(&" ".repeat(INDENT));
    }
    let mut out = String::with_capacity(text.len() + insert.len());
    out.push_str(&text[..from]);
    out.push_str(&insert);
    out.push_str(&text[to..]);
    let at = start + insert.chars().count();
    Edit {
        text: out,
        start: at,
        end: at,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn edit(text: &str, start: usize, end: usize) -> Edit {
        Edit {
            text: text.to_owned(),
            start,
            end,
        }
    }

    #[test]
    fn tab_indents_with_spaces() {
        assert_eq!(indent("x", 0, 0), edit("    x", 4, 4));
        assert_eq!(indent("ab", 2, 2), edit("ab  ", 4, 4));
        assert_eq!(indent("ä\nb\nc", 0, 3), edit("    ä\n    b\nc", 4, 11));
        // A selection that ends where a line starts leaves that line be.
        assert_eq!(indent("a\nb\nc", 0, 2), edit("    a\nb\nc", 4, 6));
        assert_eq!(indent("a\nb", 3, 1), edit("    a\n    b", 5, 11));
    }

    #[test]
    fn shift_tab_outdents() {
        assert_eq!(outdent("      x", 7, 7), edit("  x", 3, 3));
        assert_eq!(outdent("  x", 1, 1), edit("x", 0, 0));
        assert_eq!(outdent("x\n    y", 0, 0), edit("x\n    y", 0, 0));
        let text = "    a\n  b\nc";
        assert_eq!(outdent(text, 2, 11), edit("a\nb\nc", 0, 5));
    }

    #[test]
    fn enter_keeps_the_indentation() {
        assert_eq!(new_line("  x", 3, 3), edit("  x\n  ", 6, 6));
        assert_eq!(new_line("if a:", 5, 5), edit("if a:\n    ", 10, 10));
        assert_eq!(new_line("  ab", 3, 4), edit("  a\n  ", 6, 6));
        assert_eq!(new_line("x\ny", 1, 1), edit("x\n\ny", 2, 2));
    }

    #[test]
    fn the_whole_text_is_laid_out() {
        let code = "import robosim\n\n\ndef task(sim):\n    \"\"\"Says hi.\n\n    \"\"\"\n    \
                    sim.robot.say('hi # not a note')  # a note\n    return 1.5\n";
        let job = layout(code, true, Some(8));
        assert_eq!(job.text, code);
        let marked = |s: &&egui::text::LayoutSection| s.format.background != Color32::TRANSPARENT;
        let sections = job.sections.iter().filter(marked);
        let piece = |s: &egui::text::LayoutSection| {
            let range = &s.byte_range;
            &job.text[range.start.0..range.end.0]
        };
        let text: String = sections.map(piece).collect();
        assert_eq!(text, "    sim.robot.say('hi # not a note')  # a note\n");
    }

    #[test]
    fn finds_where_the_error_is() {
        let printed = [
            "Traceback (most recent call last):",
            "  File \"/data/programs/find.py\", line 12, in <module>",
            "  File \"/data/programs/modules/robosim.py\", line 900, in main",
            "  File \"/data/programs/find.py\", line 7, in task",
            "NameError: name 'robt' is not defined",
        ]
        .map(String::from);
        assert_eq!(error_line(printed.iter(), "find.py"), Some(7));
        assert_eq!(error_line(printed.iter(), "other.py"), None);
    }

    #[test]
    fn lines_count_characters_not_bytes() {
        let text = "ä\nö\nü";
        assert_eq!((byte_at(text, 2), line_at(text, 2)), (3, 2));
        assert_eq!(line_at(text, 99), 3);
        assert_eq!((line_start(text, 2), line_start(text, 3)), (2, 4));
        assert_eq!(line_start(text, 9), 5);
    }
}
