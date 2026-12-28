//! Small Python scripts that reach what Robo-Sim has no library for, such as
//! a webcam. They run with Robo-Sim's own Python and talk on their output:
//! one line of JSON, the head, which has a `kind`; and when the head has
//! `"len": N`, exactly N bytes after it, such as a JPEG picture. What goes
//! wrong comes as lines on their error output. The app may send them lines
//! of JSON, such as `{"stop": true}`.

use crate::files::{locked, write_atomic};
use crate::pyenv;
use crate::update::command;
use bevy_egui::egui;
use serde_json::Value;
use std::collections::{HashMap, VecDeque};
use std::io::{BufRead, BufReader, Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, LazyLock, Mutex};
use std::time::Duration;

/// The helper scripts that the app carries, by name. They are written into
/// the data folder before they start, as the Python modules are.
const SCRIPTS: [(&str, &str); 5] = [
    ("webcam", WEBCAM),
    ("video", VIDEO),
    ("lidar", LIDAR),
    ("bag", BAG),
    ("pdf", PDF),
];
/// Lists the cameras of this computer, and sends their pictures.
const WEBCAM: &str = include_str!("../../../python/helpers/webcam.py");
/// Makes a video of the pictures that the Sensors window recorded.
const VIDEO: &str = include_str!("../../../python/helpers/video.py");
/// Reads a real 2D lidar through its USB serial adapter.
const LIDAR: &str = include_str!("../../../python/helpers/lidar.py");
/// Plays a ROS 2 recording, a bag.
const BAG: &str = include_str!("../../../python/helpers/bag.py");
/// Makes a picture of a PDF's page, for the floor plan wizard.
const PDF: &str = include_str!("../../../python/helpers/pdf.py");

#[cfg(windows)]
const PYTHONS: [&str; 2] = ["python", "py"];
#[cfg(not(windows))]
const PYTHONS: [&str; 2] = ["python3", "python"];

/// Messages that wait to be taken: older ones are dropped beyond this.
const MOST_WAITING: usize = 32;
/// The largest message a helper may send, in bytes.
const MOST_BYTES: u64 = 64 << 20;

/// What to do when Robo-Sim's own Python is needed and not set up.
pub const SET_UP_FIRST: &str =
    "Set up Robo-Sim's Python first: Program > Python setup… > Set up Robo-Sim's Python.";

/// A message from a helper: its head, and the bytes that came after it.
#[derive(Clone, Debug, PartialEq)]
pub struct Message {
    pub head: Value,
    pub data: Vec<u8>,
}

type Queue = Arc<Mutex<VecDeque<Message>>>;

/// A helper script that runs.
pub struct Helper {
    child: Option<Child>,
    input: Option<ChildStdin>,
    queue: Queue,
    /// The last line on its error output.
    said: Arc<Mutex<Option<String>>>,
    /// Its output ended: it stopped.
    ended: Arc<AtomicBool>,
}

impl Helper {
    /// Starts python/helpers/<script>.py with Robo-Sim's Python, or this
    /// computer's if that is not set up, with these args.
    pub fn start(script: &str, args: &[String], data: &Path) -> anyhow::Result<Helper> {
        let file = put_script(script, data)?;
        let mut last = None;
        for python in pythons(data) {
            let mut python = command(python);
            python
                .arg("-u")
                .arg(&file)
                .args(args)
                .current_dir(data)
                .env("PYTHONUNBUFFERED", "1")
                .env("PYTHONIOENCODING", "utf-8")
                .env("PYTHONUTF8", "1")
                .stdin(Stdio::piped())
                .stdout(Stdio::piped())
                .stderr(Stdio::piped());
            match python.spawn() {
                Ok(child) => return Ok(Helper::watch(child)),
                Err(e) => last = Some(e),
            }
        }
        let why = last.map_or_else(|| "no Python".to_owned(), |e| e.to_string());
        anyhow::bail!("Python did not start ({why}). {}", pyenv::NO_PYTHON)
    }

    /// Reads what `child` sends, in threads of its own.
    fn watch(mut child: Child) -> Helper {
        let queue = Queue::default();
        let said = Arc::new(Mutex::new(None));
        let ended = Arc::new(AtomicBool::new(false));
        if let Some(out) = child.stdout.take() {
            let (queue, ended) = (Arc::clone(&queue), Arc::clone(&ended));
            std::thread::spawn(move || {
                let mut reader = BufReader::new(out);
                while let Ok(Some(message)) = read_message(&mut reader) {
                    let mut queue = locked(&queue);
                    queue.push_back(message);
                    while queue.len() > MOST_WAITING {
                        queue.pop_front();
                    }
                }
                ended.store(true, Ordering::Relaxed);
            });
        }
        if let Some(err) = child.stderr.take() {
            let said = Arc::clone(&said);
            std::thread::spawn(move || {
                let lines = BufReader::new(err).lines().map_while(Result::ok);
                for line in lines {
                    let line = line.trim();
                    if !line.is_empty() {
                        *locked(&said) = Some(line.to_owned());
                    }
                }
            });
        }
        Helper {
            input: child.stdin.take(),
            child: Some(child),
            queue,
            said,
            ended,
        }
    }

    /// Messages that arrived since the last call. Never waits.
    pub fn take(&mut self) -> Vec<Message> {
        locked(&self.queue).drain(..).collect()
    }

    /// The helper's last error line, or that it ended, if it did.
    pub fn problem(&self) -> Option<String> {
        let said = locked(&self.said).clone();
        match said {
            Some(line) => Some(line),
            None if self.ended.load(Ordering::Relaxed) => Some("The helper stopped.".into()),
            None => None,
        }
    }

    /// Whether it stopped.
    pub fn ended(&self) -> bool {
        self.ended.load(Ordering::Relaxed)
    }

    /// Sends the helper one line of JSON. False if it could not be sent.
    pub fn send(&mut self, line: &Value) -> bool {
        let Some(input) = &mut self.input else {
            return false;
        };
        writeln!(input, "{line}").is_ok() && input.flush().is_ok()
    }

    /// Asks the helper to stop, and stops it if it does not soon. Never
    /// waits.
    pub fn stop(&mut self) {
        self.send(&serde_json::json!({"stop": true}));
        // Its input ends too, which also tells it to stop.
        self.input = None;
        let Some(mut child) = self.child.take() else {
            return;
        };
        std::thread::spawn(move || {
            for _ in 0..10 {
                if matches!(child.try_wait(), Ok(Some(_))) {
                    return;
                }
                std::thread::sleep(Duration::from_millis(50));
            }
            let _ = child.kill();
            let _ = child.wait();
        });
    }
}

impl Drop for Helper {
    fn drop(&mut self) {
        self.stop();
    }
}

/// Reads one message: a line with its head, and the bytes that it says
/// follow. Lines that are not a head, such as something the script printed,
/// are skipped. None when the output ended.
fn read_message(reader: &mut impl BufRead) -> std::io::Result<Option<Message>> {
    let mut line = Vec::new();
    loop {
        line.clear();
        if reader.read_until(b'\n', &mut line)? == 0 {
            return Ok(None);
        }
        let Ok(head) = serde_json::from_slice::<Value>(line.trim_ascii()) else {
            continue;
        };
        if head.get("kind").is_none() {
            continue;
        }
        let len = head.get("len").and_then(Value::as_u64).unwrap_or(0);
        if len > MOST_BYTES {
            return Err(std::io::Error::other("a message was too large"));
        }
        let mut data = vec![0; len as usize];
        Read::read_exact(reader, &mut data)?;
        return Ok(Some(Message { head, data }));
    }
}

/// Writes the script called `name` into the data folder, if it is not there
/// as the app carries it, and returns where it is.
fn put_script(name: &str, data: &Path) -> anyhow::Result<PathBuf> {
    let Some((_, text)) = SCRIPTS.iter().find(|(n, _)| *n == name) else {
        anyhow::bail!("there is no helper called '{name}'");
    };
    let folder = data.join("helpers");
    std::fs::create_dir_all(&folder)?;
    let file = folder.join(format!("{name}.py"));
    if std::fs::read_to_string(&file).ok().as_deref() != Some(*text) {
        write_atomic(&file, text)?;
    }
    Ok(file)
}

/// The Pythons to try: Robo-Sim's own, when it is chosen and set up, or
/// else this computer's.
fn pythons(data: &Path) -> Vec<PathBuf> {
    match pyenv::own_python(data) {
        Some(own) => vec![own],
        None => PYTHONS.into_iter().map(PathBuf::from).collect(),
    }
}

/// Whether Robo-Sim's own Python is chosen and set up.
pub fn own_ready(data: &Path) -> bool {
    pyenv::own_python(data).is_some()
}

// Packages ----------------------------------------------------------------------

/// What is said while Python is asked which packages it has.
pub const CHECKING: &str = "Checking Robo-Sim's Python…";

/// The Python, and the packages asked about.
type Asked = (PathBuf, Vec<String>);
/// Which packages were missing, by the Python and the packages asked about.
/// None while Python is being asked.
type Checked = HashMap<Asked, Option<Vec<String>>>;

static CHECKED: LazyLock<Mutex<Checked>> = LazyLock::new(Mutex::default);
/// Counts up each time what was checked is forgotten, so that an answer
/// that was on its way then is not kept.
static ROUND: AtomicU64 = AtomicU64::new(0);
/// What installing does, or how it ended.
static INSTALLING: Mutex<Option<String>> = Mutex::new(None);
static BUSY: AtomicBool = AtomicBool::new(false);

/// Prints the packages of its arguments that are not installed.
const LACKS: &str = "import importlib.metadata as m, sys
for p in sys.argv[1:]:
    try:
        m.version(p)
    except Exception:
        print(p)
";

/// Which of these pip packages Robo-Sim's Python lacks, such as
/// `opencv-python`: all of them when no Python answers. None until that is
/// known: Python is then asked in the background, which takes a moment, and
/// [`checking`] tells so meanwhile. The answer is kept until something is
/// installed. Never waits.
pub fn missing(packages: &[&str], data: &Path) -> Option<Vec<String>> {
    let asked: Vec<String> = packages.iter().map(|p| (*p).to_owned()).collect();
    let python = pythons(data).swap_remove(0);
    let key = (python, asked);
    let mut checked = locked(&CHECKED);
    if let Some(known) = checked.get(&key) {
        return known.clone();
    }
    checked.insert(key.clone(), None);
    let round = ROUND.load(Ordering::Relaxed);
    drop(checked);
    std::thread::spawn(move || {
        let lacking = ask_python(&key);
        let mut checked = locked(&CHECKED);
        if ROUND.load(Ordering::Relaxed) == round {
            checked.insert(key, Some(lacking));
        }
    });
    None
}

/// Asks the Python which of the packages it lacks.
fn ask_python((python, asked): &Asked) -> Vec<String> {
    let mut check = command(python);
    check.args(["-c", LACKS]).args(asked).stdin(Stdio::null());
    match check.output() {
        Ok(out) if out.status.success() => lacking(&out.stdout, asked),
        _ => asked.clone(),
    }
}

/// Tells that Python is being asked which packages it has, while
/// [`missing`] does not know yet, and looks again soon.
pub fn checking(ui: &mut egui::Ui) {
    ui.horizontal(|ui| {
        ui.spinner();
        ui.weak(CHECKING);
    });
    ui.ctx().request_repaint_after(Duration::from_millis(200));
}

/// Forgets which packages were missing, so that Python is asked again.
fn forget_checked() {
    let mut checked = locked(&CHECKED);
    checked.clear();
    ROUND.fetch_add(1, Ordering::Relaxed);
}

/// The packages of `asked` that Python printed, one per line.
fn lacking(printed: &[u8], asked: &[String]) -> Vec<String> {
    let printed = String::from_utf8_lossy(printed);
    let lines: Vec<&str> = printed.lines().map(str::trim).collect();
    (asked.iter())
        .filter(|p| lines.contains(&p.as_str()))
        .cloned()
        .collect()
}

/// Installs these pip packages into Robo-Sim's Python, in the background.
/// [`installing`] tells how it goes.
pub fn install(packages: &[&str], data: &Path) {
    let Some(python) = pyenv::own_python(data) else {
        *locked(&INSTALLING) = Some(SET_UP_FIRST.into());
        return;
    };
    if BUSY.swap(true, Ordering::Relaxed) {
        return;
    }
    let packages: Vec<String> = packages.iter().map(|p| (*p).to_owned()).collect();
    let list = packages.join(" ");
    *locked(&INSTALLING) = Some(format!("Installing {list}… This can take a minute."));
    let data = data.to_owned();
    std::thread::spawn(move || {
        let mut uv = command(pyenv::uv_file(&data));
        pyenv::uv_env(&mut uv, &data);
        uv.args(["pip", "install", "--python"])
            .arg(python)
            .args(&packages)
            .stdin(Stdio::null());
        let said = match uv.output() {
            Ok(out) if out.status.success() => format!("Installed {list}."),
            Ok(out) => {
                let err = String::from_utf8_lossy(&out.stderr);
                let last = err.lines().rev().find(|l| !l.trim().is_empty());
                let why = last.unwrap_or("uv pip install did not work").trim();
                format!("{list} could not be installed: {why}")
            }
            Err(e) => format!("uv did not start: {e}. {SET_UP_FIRST}"),
        };
        // What is installed now must be asked again.
        forget_checked();
        *locked(&INSTALLING) = Some(said);
        BUSY.store(false, Ordering::Relaxed);
    });
}

/// What installing does, or how it ended, once something was installed.
pub fn installing() -> Option<String> {
    locked(&INSTALLING).clone()
}

/// Whether packages are being installed now.
pub fn busy() -> bool {
    BUSY.load(Ordering::Relaxed)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    /// Gives at most one byte for each read, as a slow pipe might.
    struct Trickle(Cursor<Vec<u8>>);

    impl Read for Trickle {
        fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
            let end = buf.len().min(1);
            self.0.read(&mut buf[..end])
        }
    }

    fn wire() -> Vec<u8> {
        let mut bytes = b"printed by the script\n\n".to_vec();
        bytes.extend(b"{\"kind\":\"frame\",\"len\":5}\n");
        bytes.extend([0, 10, 13, 255, b'\n']);
        bytes.extend(b"{\"kind\":\"cameras\",\"list\":[0,1]}\r\n");
        bytes.extend(b"{\"no\":\"kind\"}\n");
        bytes
    }

    fn all(reader: &mut impl BufRead) -> Vec<Message> {
        let mut out = Vec::new();
        while let Some(message) = read_message(reader).unwrap() {
            out.push(message);
        }
        out
    }

    #[test]
    fn reads_heads_and_their_bytes() {
        let got = all(&mut Cursor::new(wire()));
        assert_eq!(got.len(), 2);
        assert_eq!(got[0].head["kind"], "frame");
        assert_eq!(got[0].data, [0, 10, 13, 255, b'\n']);
        assert_eq!(got[1].head["list"][1], 1);
        assert!(got[1].data.is_empty());
    }

    #[test]
    fn reads_the_same_a_byte_at_a_time() {
        let slow = all(&mut BufReader::new(Trickle(Cursor::new(wire()))));
        assert_eq!(slow, all(&mut Cursor::new(wire())));
    }

    #[test]
    fn a_cut_off_message_is_an_error() {
        let mut cut = Cursor::new(b"{\"kind\":\"frame\",\"len\":9}\nabc".to_vec());
        assert!(read_message(&mut cut).is_err());
        let mut huge = Cursor::new(b"{\"kind\":\"frame\",\"len\":99999999999}\n".to_vec());
        assert!(read_message(&mut huge).is_err());
    }

    #[test]
    fn finds_what_is_lacking() {
        let asked = vec!["opencv-python".to_owned(), "pyserial".to_owned()];
        assert_eq!(lacking(b"pyserial\r\n", &asked), ["pyserial"]);
        assert!(lacking(b"", &asked).is_empty());
    }

    #[test]
    fn carries_its_scripts() {
        assert!(SCRIPTS.iter().all(|(_, text)| text.contains("kind")));
    }
}
