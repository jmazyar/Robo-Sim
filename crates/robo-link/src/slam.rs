//! What the app can tell the SLAM on a robot, such as to save its map, through
//! the ROS 2 services of each package.

use robo_msgs::{Slam, Text, decode, encode};
use serde::Serialize;

/// An order for the robot's SLAM.
#[derive(Clone, Debug, PartialEq)]
pub enum SlamOrder {
    /// Saves the map on the robot, under this name.
    Save(String),
    /// Stops adding to the map. For slam_toolbox, also goes on again.
    Pause,
    /// Goes on adding to the map.
    Resume,
    /// Only finds where the robot is on the map, without changing it.
    Localize,
    /// Adds to the map again, after `Localize`.
    Map,
}

/// How an answer tells whether it worked.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Reply {
    /// Any answer: the service answers nothing else.
    Any,
    /// A `uint8 result` that is 0 when it worked.
    Zero,
    /// A `bool result`.
    True,
    /// Cartographer's `StatusResponse`: a code that is 0 when it worked, and
    /// a message.
    Status,
}

/// One service to call.
#[derive(Clone, Debug)]
pub(crate) struct Call {
    pub service: String,
    pub request: Vec<u8>,
    pub reply: Reply,
    /// What to tell the user when it worked.
    pub done: String,
}

/// `nav2_msgs/srv/SaveMap`'s request.
#[derive(Serialize)]
struct SaveMap<'a> {
    map_topic: &'a str,
    map_url: &'a str,
    image_format: &'a str,
    map_mode: &'a str,
    free_thresh: f32,
    occupied_thresh: f32,
}

/// What the services of `slam` are called, and what they take.
pub(crate) fn calls(
    slam: Slam,
    place: &str,
    map_topic: &str,
    order: &SlamOrder,
) -> anyhow::Result<Vec<Call>> {
    // ROS 2 gives a message without fields one byte.
    let empty = || encode(&0u8);
    let usual = match slam {
        Slam::SlamToolbox => "slam_toolbox",
        // Its usual launch file starts the node "rtabmap" in the namespace
        // "rtabmap", and the node puts its services under its own name.
        Slam::Rtabmap => "rtabmap/rtabmap",
        Slam::Cartographer => "",
        Slam::Other => "map_saver",
    };
    let place = match place.trim() {
        "" => usual,
        place => place,
    };
    let call = |name: &str, request: Vec<u8>, reply, done: String| Call {
        service: match place {
            "" => name.to_owned(),
            place => format!("{place}/{name}"),
        },
        request,
        reply,
        done,
    };
    let rtabmap = |name: &str, done: &str| -> anyhow::Result<Vec<Call>> {
        Ok(vec![call(name, empty()?, Reply::Any, done.into())])
    };
    Ok(match (slam, order) {
        (Slam::SlamToolbox, SlamOrder::Save(name)) => {
            let map = format!("slam_toolbox saved the map as '{name}' (.pgm and .yaml).");
            let graph = format!("slam_toolbox saved its pose graph as '{name}', to go on from.");
            let text = Text { data: name.into() };
            let save = call("save_map", encode(&text)?, Reply::Zero, map);
            let serialize = call("serialize_map", encode(name)?, Reply::Zero, graph);
            vec![save, serialize]
        }
        (Slam::SlamToolbox, SlamOrder::Pause | SlamOrder::Resume) => {
            let done = "slam_toolbox switched between mapping and pausing.";
            let pause = call("pause_new_measurements", empty()?, Reply::Any, done.into());
            vec![pause]
        }
        (Slam::SlamToolbox, SlamOrder::Localize | SlamOrder::Map) => {
            anyhow::bail!("slam_toolbox localizes only when it is started for that")
        }
        (Slam::Rtabmap, SlamOrder::Save(_)) => rtabmap("backup", "RTAB-Map saved its database.")?,
        (Slam::Rtabmap, SlamOrder::Pause) => rtabmap("pause", "RTAB-Map paused.")?,
        (Slam::Rtabmap, SlamOrder::Resume) => rtabmap("resume", "RTAB-Map goes on.")?,
        (Slam::Rtabmap, SlamOrder::Localize) => {
            rtabmap("set_mode_localization", "RTAB-Map only localizes now.")?
        }
        (Slam::Rtabmap, SlamOrder::Map) => rtabmap("set_mode_mapping", "RTAB-Map maps again.")?,
        (Slam::Cartographer, SlamOrder::Save(name)) => {
            let file = format!("{name}.pbstream");
            let done = format!("Cartographer saved its state as '{file}'.");
            let write = call("write_state", encode(&(&file, true))?, Reply::Status, done);
            vec![write]
        }
        (Slam::Other, SlamOrder::Save(name)) => {
            let request = SaveMap {
                map_topic,
                map_url: name,
                image_format: "pgm",
                map_mode: "trinary",
                free_thresh: 0.25,
                occupied_thresh: 0.65,
            };
            let done = format!("Nav2's map_saver saved the map as '{name}' (.pgm and .yaml).");
            vec![call("save_map", encode(&request)?, Reply::True, done)]
        }
        (Slam::Cartographer | Slam::Other, _) => {
            anyhow::bail!("this cannot be told to the robot's SLAM while it runs")
        }
    })
}

/// Whether the answer says that it worked, and if not, why.
pub(crate) fn worked(reply: Reply, answer: &[u8]) -> Result<(), String> {
    let failed = |e: anyhow::Error| format!("the answer cannot be read: {e:#}");
    match reply {
        Reply::Any => Ok(()),
        Reply::Zero => match decode::<u8>(answer).map_err(failed)? {
            0 => Ok(()),
            code => Err(format!("it failed with code {code}")),
        },
        Reply::True => match decode::<bool>(answer).map_err(failed)? {
            true => Ok(()),
            false => Err("it did not work".into()),
        },
        Reply::Status => match decode::<(u8, String)>(answer).map_err(failed)? {
            (0, _) => Ok(()),
            (_, message) => Err(message),
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_package_has_its_own_services() -> anyhow::Result<()> {
        let save = SlamOrder::Save("hall".into());
        let toolbox = calls(Slam::SlamToolbox, "", "map", &save)?;
        assert_eq!(toolbox[0].service, "slam_toolbox/save_map");
        assert_eq!(toolbox[1].service, "slam_toolbox/serialize_map");
        let other = calls(Slam::Other, "", "map", &save)?;
        assert_eq!(other[0].service, "map_saver/save_map");
        let rtabmap = calls(Slam::Rtabmap, "", "map", &SlamOrder::Pause)?;
        assert_eq!(rtabmap[0].service, "rtabmap/rtabmap/pause");
        let moved = calls(Slam::Rtabmap, "r1/rtabmap", "map", &SlamOrder::Localize)?;
        assert_eq!(moved[0].service, "r1/rtabmap/set_mode_localization");
        // An empty request is one byte, after the CDR header.
        assert_eq!(moved[0].request.len(), 5);
        let cartographer = calls(Slam::Cartographer, "", "map", &save)?;
        assert_eq!(cartographer[0].service, "write_state");
        let pause = calls(Slam::Cartographer, "", "map", &SlamOrder::Pause);
        assert!(pause.is_err());
        Ok(())
    }

    #[test]
    fn answers_tell_whether_it_worked() -> anyhow::Result<()> {
        assert!(worked(Reply::Zero, &encode(&0u8)?).is_ok());
        assert!(worked(Reply::Zero, &encode(&1u8)?).is_err());
        assert!(worked(Reply::True, &encode(&false)?).is_err());
        let status = encode(&(3u8, "no such trajectory".to_owned()))?;
        let why = worked(Reply::Status, &status);
        assert_eq!(why, Err("no such trajectory".into()));
        Ok(())
    }
}
