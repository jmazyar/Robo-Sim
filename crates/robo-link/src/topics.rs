//! Listens to a ROS 2 sensor's topic without connecting a robot, so that a
//! simulated robot can use what a real camera, laser scanner or IMU
//! measures.

use crate::ros::{Latest, Link};
use crate::{Address, Offer, Picture};
use robo_msgs::{CompressedImage, Image, Imu, LaserScan};
use std::time::Duration;

/// What a sensor's topic carries.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SensorTopic {
    /// `sensor_msgs/Image`, or `sensor_msgs/CompressedImage` when its name
    /// ends in `compressed`, as image_transport names them.
    Camera,
    /// `sensor_msgs/LaserScan`
    Scanner,
    /// `sensor_msgs/Imu`
    Imu,
}

impl SensorTopic {
    /// Whether a topic of `kind`, such as `sensor_msgs/msg/LaserScan`, can
    /// serve.
    pub fn takes(self, kind: &str) -> bool {
        let name = kind.rsplit('/').next().unwrap_or(kind);
        match self {
            Self::Camera => matches!(name, "Image" | "CompressedImage"),
            Self::Scanner => name == "LaserScan",
            Self::Imu => name == "Imu",
        }
    }
}

/// The newest message of a topic, once it has come.
enum Feed {
    Picture(Latest<anyhow::Result<Picture>>),
    Scan(Latest<LaserScan>),
    Imu(Latest<Imu>),
}

/// What came on a topic since it was last asked.
pub enum Measured {
    Picture(anyhow::Result<Picture>),
    Scan(LaserScan),
    /// Boxed: much larger than the others.
    Imu(Box<Imu>),
}

/// A sensor's topic that is listened to. It stops being listened to when
/// this is dropped.
pub struct Listened {
    feed: Feed,
    /// The connection that it comes on, which closes with it.
    _link: Link,
}

impl Listened {
    /// Listens to `topic` at `address`, for what `kind` of sensor measures.
    /// Unpacking pictures happens as they arrive, on the connection's own
    /// thread.
    pub fn open(address: &Address, topic: &str, kind: SensorTopic) -> anyhow::Result<Self> {
        let topic = topic.trim();
        anyhow::ensure!(!topic.is_empty(), "no topic given");
        let link = Link::open(address)?;
        let feed = match kind {
            // image_transport's name for compressed pictures.
            SensorTopic::Camera if topic.ends_with("compressed") => {
                let unpack = |p: CompressedImage| Picture::from_compressed(&p);
                Feed::Picture(link.latest_with(topic, unpack)?)
            }
            SensorTopic::Camera => {
                let unpack = |p: Image| Picture::from_image(&p);
                Feed::Picture(link.latest_with(topic, unpack)?)
            }
            SensorTopic::Scanner => Feed::Scan(link.latest(topic)?),
            SensorTopic::Imu => Feed::Imu(link.latest(topic)?),
        };
        Ok(Self { feed, _link: link })
    }

    /// The newest message, if one came since the last call. Never waits.
    pub fn take(&self) -> Option<Measured> {
        match &self.feed {
            Feed::Picture(latest) => latest.take().map(Measured::Picture),
            Feed::Scan(latest) => latest.take().map(Measured::Scan),
            Feed::Imu(latest) => latest.take().map(|imu| Measured::Imu(Box::new(imu))),
        }
    }
}

/// The topics at `address` that a sensor of `kind` could use, sorted by
/// name. Listens for `wait`, as the topics come in a moment after the
/// connection is made.
pub fn sensor_topics(
    address: &Address,
    kind: SensorTopic,
    wait: Duration,
) -> anyhow::Result<Vec<Offer>> {
    let told = crate::describe(address, wait)?;
    Ok(useful(told.offers, kind))
}

/// The offers that a sensor of `kind` could use: topics that are sent, of
/// its kind, each once.
fn useful(offers: Vec<Offer>, kind: SensorTopic) -> Vec<Offer> {
    let mut useful: Vec<Offer> = (offers.into_iter())
        .filter(|o| !o.listens && kind.takes(&o.kind))
        .collect();
    useful.sort();
    useful.dedup_by(|a, b| a.topic == b.topic);
    useful
}

#[cfg(test)]
mod tests {
    use super::*;

    fn offer(topic: &str, kind: &str, listens: bool) -> Offer {
        Offer {
            topic: topic.into(),
            kind: kind.into(),
            listens,
        }
    }

    #[test]
    fn keeps_the_topics_a_sensor_can_use() {
        let offers = vec![
            offer("scan", "sensor_msgs/msg/LaserScan", false),
            offer("camera/image_raw", "sensor_msgs/msg/Image", false),
            offer("camera/compressed", "CompressedImage", false),
            offer("camera/image_raw", "sensor_msgs/msg/Image", false),
            offer("cmd_vel", "geometry_msgs/msg/Twist", true),
            offer("imu", "sensor_msgs/msg/Imu", true),
        ];
        let cameras = useful(offers.clone(), SensorTopic::Camera);
        let topics: Vec<&str> = cameras.iter().map(|o| o.topic.as_str()).collect();
        assert_eq!(topics, ["camera/compressed", "camera/image_raw"]);
        assert_eq!(useful(offers.clone(), SensorTopic::Scanner).len(), 1);
        // One that only listens to it sends nothing.
        assert!(useful(offers, SensorTopic::Imu).is_empty());
    }

    #[test]
    fn knows_the_kinds_by_their_names() {
        assert!(SensorTopic::Camera.takes("sensor_msgs/msg/CompressedImage"));
        assert!(SensorTopic::Imu.takes("Imu"));
        assert!(!SensorTopic::Scanner.takes("sensor_msgs/msg/PointCloud2"));
    }
}
