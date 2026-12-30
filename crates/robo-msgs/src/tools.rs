//! Tools on an arm: grippers, suction cups, magnets, pens, welding torches and
//! screwdrivers. A robot file lists them as `[[type.arm.tool]]`, and takes the
//! ready-made ones of `robots/tools` with `use = "suction"`.

use crate::{Arm, Gripper};
use anyhow::{Context, bail, ensure};
use serde::{Deserialize, Deserializer};
use std::fmt;
use std::path::PathBuf;

/// The tool that `[type.arm.gripper]` makes.
pub const GRIPPER: &str = "gripper";
/// The bare flange, of an arm without `[type.arm.gripper]`.
pub const FLANGE: &str = "flange";

/// The name of the arm's pose `home`, for `Step::Pose`.
pub const HOME_POSE: &str = "home";

/// The name of the pose that joint angles set by hand go to, such as with
/// the sliders of the app's arm windows: the arm moves joint by joint, as to
/// a pose with a name. A robot file's pose names have no spaces, so none is
/// called so.
pub const HAND_POSE: &str = "set by hand";

/// Why a real arm does not change its tool.
pub const NO_CHANGER: &str = "A real arm cannot change its tool by itself. If somebody changes \
                              it by hand, add changer = \"manual\" under [type.arm] in the \
                              robot file.";

/// How close the tool point must be to take something, unless the file says.
const GRASP: f64 = 0.03;

/// What a tool does.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ToolKind {
    /// Nothing: the bare flange.
    None,
    /// Takes what is between its fingers.
    Gripper,
    /// Takes a loose box by its flat top.
    Suction,
    /// Takes loose things made of metal.
    Magnet,
    /// Draws a line on what it touches.
    Pen,
    /// Welds: leaves a seam on what it touches.
    Torch,
    /// Turns.
    Screwdriver,
}

impl ToolKind {
    /// Whether turning it on takes hold of something.
    pub fn takes(self) -> bool {
        matches!(self, Self::Gripper | Self::Suction | Self::Magnet)
    }

    /// Whether it leaves a line on surfaces while it is on.
    pub fn draws(self) -> bool {
        matches!(self, Self::Pen | Self::Torch)
    }

    /// How long turning it on or off takes, in seconds.
    pub fn switch_time(self) -> f64 {
        match self {
            Self::Gripper => 0.8,
            Self::Suction => 0.5,
            _ => 0.2,
        }
    }
}

/// How a real arm turns a tool on and off: `output = { kind = "ur-digital",
/// pin = 0 }`.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(tag = "kind", rename_all = "kebab-case")]
pub enum ToolOutput {
    /// A digital output of a Universal Robots arm, set through its script
    /// port: on while the tool is on.
    UrDigital {
        pin: u8,
        /// One of the control box's standard outputs, 0 to 7, instead of one
        /// of the tool connector's at the wrist, 0 and 1.
        #[serde(default)]
        cabinet: bool,
    },
    /// A control_msgs/GripperCommand action, such as the one of ros2_control's
    /// gripper_action_controller.
    RosGripper {
        /// Such as "/gripper_controller/gripper_cmd".
        action: String,
        /// The position to go to when off. What it means is up to the
        /// controller: the defaults are those of a Robotiq 2F-85.
        #[serde(default)]
        open: f64,
        /// The position to go to when on.
        #[serde(default = "robotiq_closed")]
        closed: f64,
        /// The most force to use, in N.
        #[serde(default = "robotiq_effort")]
        effort: f64,
    },
}

fn robotiq_closed() -> f64 {
    0.8
}

fn robotiq_effort() -> f64 {
    20.0
}

/// How a real arm gets another tool.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Changer {
    /// Somebody changes it by hand, when asked.
    Manual,
}

/// One tool, `[[type.arm.tool]]` in the robot file.
#[derive(Clone, Debug, Deserialize)]
#[serde(try_from = "ToolFile")]
pub struct Tool {
    pub name: String,
    pub kind: ToolKind,
    /// A mesh or URDF file, relative to the robot file, fixed to the arm's
    /// tool link. None: a simple shape for its kind.
    pub model: Option<PathBuf>,
    /// From the tool link to the tool point (TCP), which goals are for: x, y,
    /// z in metres in the link's frame.
    pub offset: [f64; 3],
    /// Turns the tool point's frame so that its z axis points out of the
    /// tool: roll, pitch and yaw in rad.
    pub rotation: [f64; 3],
    /// In kg.
    pub mass: f64,
    /// How close the tool point must be to what it takes, or to the surface
    /// it draws on, in metres.
    pub reach: f64,
    /// The heaviest thing it can take, in kg. None: anything.
    pub payload: Option<f64>,
    /// How wide the line of a pen or torch is, in metres.
    pub width: f64,
    /// For a gripper whose fingers are joints of the arm's URDF.
    pub fingers: Option<Gripper>,
    /// How a real arm turns it on and off. None: only a gripper with
    /// `fingers` can be, as before.
    pub output: Option<ToolOutput>,
}

/// A tool as the file gives it: what it leaves out comes from the ready-made
/// tool that it uses, if any.
#[derive(Clone, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct ToolFile {
    #[serde(rename = "use")]
    base: Option<String>,
    name: Option<String>,
    kind: Option<ToolKind>,
    model: Option<PathBuf>,
    offset: Option<[f64; 3]>,
    rotation: Option<[f64; 3]>,
    mass: Option<f64>,
    reach: Option<f64>,
    payload: Option<f64>,
    width: Option<f64>,
    joints: Option<Vec<String>>,
    open: Option<Vec<f64>>,
    closed: Option<Vec<f64>>,
    output: Option<ToolOutput>,
}

impl TryFrom<ToolFile> for Tool {
    type Error = anyhow::Error;

    fn try_from(own: ToolFile) -> anyhow::Result<Self> {
        let base = match own.base.as_deref() {
            Some(name) => ready_made(name)?,
            None => ToolFile::default(),
        };
        let name = (own.name.or(own.base))
            .context("each [[type.arm.tool]] needs a name, or `use` for a ready-made tool")?;
        let kind =
            (own.kind.or(base.kind)).with_context(|| format!("the tool '{name}' needs a kind"))?;
        let reach = own.reach.or(base.reach).unwrap_or(GRASP);
        let fingers = match (own.joints, own.open, own.closed) {
            (Some(joints), Some(open), Some(closed)) => Some(Gripper {
                joints,
                open,
                closed,
                reach,
            }),
            (None, None, None) => None,
            _ => bail!("the tool '{name}' needs all of joints, open and closed, or none"),
        };
        ensure!(
            fingers.is_none() || kind == ToolKind::Gripper,
            "the tool '{name}' has finger joints, so its kind must be \"gripper\""
        );
        let width = match kind {
            ToolKind::Torch => 0.006,
            _ => 0.002,
        };
        Ok(Self {
            name,
            kind,
            model: own.model.or(base.model),
            offset: own.offset.or(base.offset).unwrap_or_default(),
            rotation: own.rotation.or(base.rotation).unwrap_or_default(),
            mass: own.mass.or(base.mass).unwrap_or_default(),
            reach,
            payload: own.payload.or(base.payload),
            width: own.width.or(base.width).unwrap_or(width),
            fingers,
            output: own.output.or(base.output),
        })
    }
}

/// The ready-made tools of `robots/tools`, which a robot file takes with
/// `use = "..."`: first one of each kind, then real grippers that are sold.
pub const READY_MADE_TOOLS: [&str; 10] = [
    "gripper",
    "suction",
    "magnet",
    "pen",
    "torch",
    "screwdriver",
    "robotiq_2f_85",
    "robotiq_2f_140",
    "onrobot_rg2",
    "franka_hand",
];

fn ready_made(name: &str) -> anyhow::Result<ToolFile> {
    let text = match name {
        "gripper" => include_str!("../../../robots/tools/gripper.toml"),
        "suction" => include_str!("../../../robots/tools/suction.toml"),
        "magnet" => include_str!("../../../robots/tools/magnet.toml"),
        "pen" => include_str!("../../../robots/tools/pen.toml"),
        "torch" => include_str!("../../../robots/tools/torch.toml"),
        "screwdriver" => include_str!("../../../robots/tools/screwdriver.toml"),
        "robotiq_2f_85" => include_str!("../../../robots/tools/robotiq_2f_85.toml"),
        "robotiq_2f_140" => include_str!("../../../robots/tools/robotiq_2f_140.toml"),
        "onrobot_rg2" => include_str!("../../../robots/tools/onrobot_rg2.toml"),
        "franka_hand" => include_str!("../../../robots/tools/franka_hand.toml"),
        _ => bail!(
            "there is no ready-made tool '{name}', only {}",
            READY_MADE_TOOLS.join(", ")
        ),
    };
    let file: ToolFile =
        toml::from_str(text).with_context(|| format!("in robots/tools/{name}.toml"))?;
    ensure!(
        file.base.is_none() && file.name.is_none(),
        "robots/tools/{name}.toml must have neither `use` nor `name`"
    );
    Ok(file)
}

impl Arm {
    /// Every tool that can be fitted. The first one is what `tool_offset`,
    /// `tool_rotation` and `[type.arm.gripper]` make: "gripper", or else
    /// "flange", the bare flange. Then those of `[[type.arm.tool]]`.
    pub fn tools(&self) -> Vec<Tool> {
        let mut first = Tool {
            name: FLANGE.into(),
            kind: ToolKind::None,
            model: None,
            offset: self.tool_offset,
            rotation: self.tool_rotation,
            mass: 0.0,
            reach: GRASP,
            payload: None,
            width: 0.0,
            fingers: None,
            output: None,
        };
        if let Some(g) = &self.gripper {
            first.name = GRIPPER.into();
            first.kind = ToolKind::Gripper;
            first.reach = g.reach;
            first.fingers = Some(g.clone());
        }
        std::iter::once(first)
            .chain(self.listed_tools.iter().cloned())
            .collect()
    }

    /// Some tool takes, holds or works, not only the bare flange: without
    /// copying the tools, for a window that asks every frame.
    pub fn has_tool(&self) -> bool {
        self.gripper.is_some() || self.listed_tools.iter().any(|t| t.kind != ToolKind::None)
    }

    /// The tool of that name.
    pub fn tool(&self, name: &str) -> Option<Tool> {
        self.tools().into_iter().find(|t| t.name == name)
    }

    /// The tool fitted at start-up: `start_tool`, or else the first.
    pub fn fitted_at_start(&self) -> Tool {
        self.tools().swap_remove(self.start_index())
    }

    /// Where in `tools()` the tool fitted at start-up is.
    pub fn start_index(&self) -> usize {
        let tools = self.tools();
        (self.start_tool.as_ref())
            .and_then(|name| tools.iter().position(|t| t.name == *name))
            .unwrap_or(0)
    }

    /// The names of all tools, to say which there are.
    pub fn tool_names(&self) -> String {
        let names: Vec<String> = self.tools().into_iter().map(|t| t.name).collect();
        names.join(", ")
    }

    /// The joint angles of the pose with this name: "home", or one of
    /// `poses`. None if the arm has no such pose.
    pub fn pose(&self, name: &str) -> Option<&[f64]> {
        match name {
            HOME_POSE => Some(&self.home),
            _ => self.poses.get(name).map(Vec::as_slice),
        }
    }

    /// The names of the arm's poses, "home" first, to say which there are.
    pub fn pose_names(&self) -> Vec<&str> {
        let named = self.poses.keys().map(String::as_str);
        std::iter::once(HOME_POSE).chain(named).collect()
    }

    /// Unique names, a known start tool, poses with as many angles as
    /// `home`, and numbers that make sense.
    pub(crate) fn check_tools(&self, section: &str) -> anyhow::Result<()> {
        let tools = self.tools();
        for (i, t) in tools.iter().enumerate() {
            let at = format!("{section}.tool '{}'", t.name);
            ToolName::new(&t.name).with_context(|| format!("in {at}"))?;
            ensure!(
                tools[..i].iter().all(|o| o.name != t.name),
                "{section}: there are two tools called '{}'",
                t.name
            );
            ensure!(
                t.offset.iter().chain(&t.rotation).all(|v| v.is_finite()),
                "{at}: offset and rotation must be finite numbers"
            );
            ensure!(
                t.mass.is_finite() && t.mass >= 0.0,
                "{at}: mass is {}; it must not be below 0",
                t.mass
            );
            ensure!(
                t.reach.is_finite() && t.reach > 0.0,
                "{at}: reach is {}; it must be more than 0",
                t.reach
            );
            ensure!(
                t.width.is_finite() && t.width >= 0.0,
                "{at}: width is {}; it must not be below 0",
                t.width
            );
            if let Some(p) = t.payload {
                ensure!(
                    p.is_finite() && p > 0.0,
                    "{at}: payload is {p}; it must be more than 0"
                );
            }
            if let Some(g) = &t.fingers {
                ensure!(
                    g.open.len() == g.joints.len() && g.closed.len() == g.joints.len(),
                    "the gripper needs one 'open' and one 'closed' position per joint"
                );
            }
            check_output(&at, t.output.as_ref())?;
        }
        if let Some(name) = &self.start_tool {
            ensure!(
                tools.iter().any(|t| t.name == *name),
                "{section}.start_tool is '{name}', but the tools are {}",
                self.tool_names()
            );
        }
        for (name, angles) in &self.poses {
            let at = format!("{section}.poses.{name}");
            ensure!(
                name != HOME_POSE,
                "{section}.poses: 'home' is the arm's home already; give the pose another name"
            );
            Words::new(name).with_context(|| format!("in {section}.poses"))?;
            ensure!(
                angles.len() == self.home.len(),
                "{at} has {} angles, but home has {}: one for each joint",
                angles.len(),
                self.home.len()
            );
            ensure!(
                angles.iter().all(|v| v.is_finite()),
                "{at}: each angle must be a plain number"
            );
        }
        Ok(())
    }
}

fn check_output(at: &str, output: Option<&ToolOutput>) -> anyhow::Result<()> {
    match output {
        Some(ToolOutput::UrDigital { pin, cabinet }) => {
            let most = if *cabinet { 7 } else { 1 };
            ensure!(
                *pin <= most,
                "{at}: output pin is {pin}; it must be at most {most}"
            );
        }
        Some(ToolOutput::RosGripper {
            action,
            open,
            closed,
            effort,
        }) => {
            ensure!(
                !action.trim().is_empty(),
                "{at}: output action must not be empty"
            );
            ensure!(
                [open, closed, effort].iter().all(|v| v.is_finite()),
                "{at}: output open, closed and effort must be finite numbers"
            );
        }
        None => {}
    }
    Ok(())
}

/// A tool's name, which can be copied like a number. At most
/// [`ToolName::MAX`] bytes.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct ToolName {
    len: u8,
    bytes: [u8; ToolName::MAX],
}

impl ToolName {
    pub const MAX: usize = 31;

    pub fn new(name: &str) -> anyhow::Result<Self> {
        ensure!(
            !name.is_empty() && name.len() <= Self::MAX,
            "a tool's name must have 1 to {} bytes, and '{name}' has {}",
            Self::MAX,
            name.len()
        );
        let mut bytes = [0; Self::MAX];
        bytes[..name.len()].copy_from_slice(name.as_bytes());
        Ok(Self {
            len: name.len() as u8,
            bytes,
        })
    }

    pub fn as_str(&self) -> &str {
        // Always made of a whole `str`.
        std::str::from_utf8(&self.bytes[..usize::from(self.len)]).unwrap_or_default()
    }
}

impl fmt::Debug for ToolName {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:?}", self.as_str())
    }
}

impl fmt::Display for ToolName {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

impl<'de> Deserialize<'de> for ToolName {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        let name = String::deserialize(d)?;
        Self::new(&name).map_err(serde::de::Error::custom)
    }
}

/// A few words that can be copied like a number, such as what a robot says or
/// the name of what it looks for. At most [`Words::MAX`] bytes.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct Words {
    len: u8,
    bytes: [u8; Words::MAX],
}

impl Words {
    pub const MAX: usize = 63;

    pub fn new(words: &str) -> anyhow::Result<Self> {
        ensure!(
            !words.trim().is_empty() && words.len() <= Self::MAX,
            "words must have 1 to {} bytes, and '{words}' has {}",
            Self::MAX,
            words.len()
        );
        let mut bytes = [0; Self::MAX];
        bytes[..words.len()].copy_from_slice(words.as_bytes());
        Ok(Self {
            len: words.len() as u8,
            bytes,
        })
    }

    pub fn as_str(&self) -> &str {
        // Always made of a whole `str`.
        std::str::from_utf8(&self.bytes[..usize::from(self.len)]).unwrap_or_default()
    }
}

impl fmt::Debug for Words {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:?}", self.as_str())
    }
}

impl fmt::Display for Words {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

impl<'de> Deserialize<'de> for Words {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        let words = String::deserialize(d)?;
        Self::new(&words).map_err(serde::de::Error::custom)
    }
}

/// The tool fitted to an arm now, and whether it is on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fitted {
    pub name: ToolName,
    pub on: bool,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{RobotConfig, RobotKind};

    fn arm(text: &str) -> anyhow::Result<Arm> {
        let RobotKind::Arm(arm) = RobotConfig::parse(text)?.kind else {
            bail!("not an arm");
        };
        Ok(arm)
    }

    const ARM: &str = "name = \"Arm\"\n[type.arm]\nurdf = \"arm.urdf\"\n\
                       tool_link = \"tool0\"\ntool_offset = [0.0, 0.0, 0.04]\n\
                       home = [0.0]\nspeed = 0.5\n";

    #[test]
    fn one_gripper_is_one_tool() -> anyhow::Result<()> {
        let tools = arm(ARM)?.tools();
        assert_eq!(tools.len(), 1);
        assert_eq!(tools[0].name, "flange");
        assert_eq!(tools[0].kind, ToolKind::None);
        let text =
            format!("{ARM}[type.arm.gripper]\njoints = [\"a\"]\nopen = [0.05]\nclosed = [0.0]\n");
        let fitted = arm(&text)?.fitted_at_start();
        assert_eq!(fitted.name, "gripper");
        assert_eq!(fitted.offset, [0.0, 0.0, 0.04]);
        assert_eq!(fitted.fingers.map(|g| g.joints), Some(vec!["a".into()]));
        Ok(())
    }

    #[test]
    fn a_list_of_tools_fills_in_the_ready_made_ones() -> anyhow::Result<()> {
        let text = format!(
            "{ARM}start_tool = \"cup\"\n\
             [[type.arm.tool]]\nuse = \"suction\"\nname = \"cup\"\npayload = 1.0\n\
             [[type.arm.tool]]\nuse = \"pen\"\n\
             [[type.arm.tool]]\nname = \"spray\"\nkind = \"pen\"\nwidth = 0.05\n"
        );
        let a = arm(&text)?;
        assert_eq!(a.tool_names(), "flange, cup, pen, spray");
        let cup = a.fitted_at_start();
        assert_eq!(cup.kind, ToolKind::Suction);
        // From robots/tools/suction.toml, but for the payload.
        assert_eq!((cup.offset, cup.reach), ([0.0, 0.0, 0.10], 0.02));
        assert_eq!(cup.payload, Some(1.0));
        let pen = a.tool("pen").context("no pen")?;
        assert_eq!((pen.kind, pen.width), (ToolKind::Pen, 0.002));
        assert_eq!(a.tool("spray").map(|t| t.width), Some(0.05));
        Ok(())
    }

    #[test]
    fn wrong_tools_are_refused() {
        let error = |more: &str| {
            let text = format!("{ARM}{more}");
            let e = arm(&text).err();
            e.map(|e| format!("{e:#}")).unwrap_or_default()
        };
        let pen = "[[type.arm.tool]]\nuse = \"pen\"\n";
        let unknown = error(&format!("start_tool = \"drill\"\n{pen}"));
        assert!(unknown.contains("start_tool is 'drill'"), "{unknown}");
        let twice = error(&format!("{pen}{pen}"));
        assert!(twice.contains("two tools called 'pen'"), "{twice}");
        let same = error("[[type.arm.tool]]\nname = \"flange\"\nkind = \"pen\"\n");
        assert!(same.contains("two tools called 'flange'"), "{same}");
        let made_up = error("[[type.arm.tool]]\nuse = \"laser\"\n");
        assert!(made_up.contains("no ready-made tool 'laser'"), "{made_up}");
        let heavy = error("[[type.arm.tool]]\nuse = \"magnet\"\npayload = -1.0\n");
        assert!(heavy.contains("payload is -1"), "{heavy}");
        let pin = error(
            "[[type.arm.tool]]\nuse = \"suction\"\n\
             output = { kind = \"ur-digital\", pin = 3 }\n",
        );
        assert!(pin.contains("at most 1"), "{pin}");
        let kindless = error("[[type.arm.tool]]\nname = \"thing\"\n");
        assert!(kindless.contains("needs a kind"), "{kindless}");
    }

    #[test]
    fn poses_have_one_angle_per_joint() -> anyhow::Result<()> {
        let a = arm(&format!("{ARM}[type.arm.poses]\nup = [1.0]\n"))?;
        assert_eq!(a.pose("up"), Some(&[1.0][..]));
        assert_eq!(a.pose("home"), Some(&[0.0][..]));
        assert_eq!(a.pose("down"), None);
        assert_eq!(a.pose_names(), ["home", "up"]);
        let error = |poses: &str| {
            let text = format!("{ARM}[type.arm.poses]\n{poses}\n");
            let e = arm(&text).err();
            e.map(|e| format!("{e:#}")).unwrap_or_default()
        };
        let long = error("up = [1.0, 2.0]");
        assert!(long.contains("type.arm.poses.up has 2 angles"), "{long}");
        let home = error("home = [1.0]");
        assert!(home.contains("another name"), "{home}");
        let blank = error("\" \" = [1.0]");
        assert!(blank.contains("type.arm.poses"), "{blank}");
        Ok(())
    }

    #[test]
    fn the_six_axis_arm_offers_every_kind() -> anyhow::Result<()> {
        let a = arm(include_str!("../../../robots/arm6.toml"))?;
        assert_eq!(a.fitted_at_start().name, GRIPPER);
        assert_eq!(a.tools().len(), 6);
        for name in &READY_MADE_TOOLS[..6] {
            assert!(a.tool(name).is_some(), "{name}");
        }
        Ok(())
    }

    #[test]
    fn every_ready_made_tool_loads() -> anyhow::Result<()> {
        for name in READY_MADE_TOOLS {
            let a = arm(&format!("{ARM}[[type.arm.tool]]\nuse = \"{name}\"\n"))?;
            let tool = a.tool(name).with_context(|| format!("no {name}"))?;
            assert!(tool.mass > 0.0 && tool.reach > 0.0, "{name}");
        }
        let hand = arm(&format!("{ARM}[[type.arm.tool]]\nuse = \"franka_hand\"\n"))?;
        let hand = hand.tool("franka_hand").context("no hand")?;
        assert_eq!((hand.kind, hand.payload), (ToolKind::Gripper, Some(3.0)));
        Ok(())
    }

    #[test]
    fn tool_names_are_copied_whole() -> anyhow::Result<()> {
        let name = ToolName::new("suction")?;
        assert_eq!(name.as_str(), "suction");
        assert_eq!(format!("{name:?}"), "\"suction\"");
        assert!(ToolName::new("").is_err());
        assert!(ToolName::new(&"x".repeat(32)).is_err());
        assert_eq!(Words::new("a red crate")?.to_string(), "a red crate");
        assert!(Words::new(" ").is_err());
        assert!(Words::new(&"x".repeat(64)).is_err());
        Ok(())
    }
}
