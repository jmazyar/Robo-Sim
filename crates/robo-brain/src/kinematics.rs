//! Forward and inverse kinematics for robots described by a URDF.

use anyhow::{Context, bail, ensure};
use nalgebra::{
    DVector, Dyn, Isometry3, Matrix6, OMatrix, Translation3, U6, Unit, UnitQuaternion, Vector3,
    Vector6,
};
use robo_msgs::{Arm, Pose, Tool};
use std::path::Path;
use urdf_rs::JointType;

struct Joint {
    /// From the previous joint, at angle zero.
    origin: Isometry3<f64>,
    /// `None` for a fixed joint.
    drive: Option<Drive>,
}

struct Drive {
    axis: Unit<Vector3<f64>>,
    slides: bool,
}

pub struct JointLimit {
    pub name: String,
    pub min: f64,
    pub max: f64,
    pub speed: f64,
}

pub struct Chain {
    joints: Vec<Joint>,
    /// The moving joints, from the base to the tool.
    pub limits: Vec<JointLimit>,
}

type Jacobian = OMatrix<f64, U6, Dyn>;

/// How many starting points `Chain::solve` tries at most.
const ATTEMPTS: usize = 60;
/// `Chain::solve` stops once this many starting points in a row found
/// nothing nearer than the best so far.
const PATIENCE: usize = 20;
/// Joint values this close to where the search began, in rad, are taken at
/// once.
const NEAR: f64 = 0.05;

impl Chain {
    /// To the tool point of the tool fitted at start-up.
    pub fn of(arm: &Arm) -> anyhow::Result<Self> {
        let mut chain = Self::load(&arm.urdf, &arm.tool_link)?;
        chain.joints.push(Joint {
            origin: tool_point(&arm.fitted_at_start()),
            drive: None,
        });
        Ok(chain)
    }

    /// To the tool point of another tool, for a chain made by `of`.
    pub fn set_tool(&mut self, tool: &Tool) {
        if let Some(last) = self.joints.last_mut() {
            last.origin = tool_point(tool);
        }
    }

    pub fn load(urdf: &Path, tool_link: &str) -> anyhow::Result<Self> {
        let robot = urdf_rs::read_file(urdf)
            .with_context(|| format!("cannot read URDF file {}", urdf.display()))?;
        Self::from_robot(&robot, tool_link)
    }

    pub fn from_robot(robot: &urdf_rs::Robot, tool_link: &str) -> anyhow::Result<Self> {
        ensure!(
            robot.links.iter().any(|l| l.name == tool_link),
            "the URDF has no link '{tool_link}'"
        );
        let mut joints = Vec::new();
        let mut limits = Vec::new();
        let mut link = tool_link;
        while let Some(j) = robot.joints.iter().find(|j| j.child.link == link) {
            ensure!(
                joints.len() <= robot.joints.len(),
                "the URDF's joints form a loop"
            );
            let xyz = Vector3::from(j.origin.xyz.0);
            let [r, p, y] = j.origin.rpy.0;
            let slides = match j.joint_type {
                JointType::Fixed => None,
                JointType::Revolute | JointType::Continuous => Some(false),
                JointType::Prismatic => Some(true),
                _ => bail!("joint '{}' has an unsupported type", j.name),
            };
            let drive = match slides {
                None => None,
                Some(slides) => {
                    let endless = j.joint_type == JointType::Continuous;
                    let (lower, upper) = (j.limit.lower, j.limit.upper);
                    ensure!(
                        endless || (lower.is_finite() && upper.is_finite() && lower <= upper),
                        "joint '{}' has the limits lower = {lower} and upper = {upper}: lower \
                         must not be above upper",
                        j.name
                    );
                    limits.push(JointLimit {
                        name: j.name.clone(),
                        min: if endless { f64::NEG_INFINITY } else { lower },
                        max: if endless { f64::INFINITY } else { upper },
                        speed: if j.limit.velocity > 0.0 {
                            j.limit.velocity
                        } else {
                            1.0
                        },
                    });
                    let axis = Unit::try_new(Vector3::from(j.axis.xyz.0), 1e-9)
                        .with_context(|| format!("joint '{}' has a zero axis", j.name))?;
                    Some(Drive { axis, slides })
                }
            };
            joints.push(Joint {
                origin: Isometry3::from_parts(
                    Translation3::from(xyz),
                    UnitQuaternion::from_euler_angles(r, p, y),
                ),
                drive,
            });
            link = &j.parent.link;
        }
        ensure!(
            !limits.is_empty(),
            "no moving joint leads to link '{tool_link}'"
        );
        joints.reverse();
        limits.reverse();
        Ok(Self { joints, limits })
    }

    /// The pose of every joint, and of the tool as the last element. A
    /// moving joint that `q` has no value for stands at 0, as in the
    /// simulation.
    pub fn frames(&self, q: &[f64]) -> Vec<Isometry3<f64>> {
        let mut at = Isometry3::identity();
        let mut q = q.iter();
        let mut frames = Vec::with_capacity(self.joints.len());
        for j in &self.joints {
            at *= j.origin;
            if let Some(d) = &j.drive {
                let v = q.next().copied().unwrap_or(0.0);
                at *= if d.slides {
                    Isometry3::from_parts((d.axis.into_inner() * v).into(), Default::default())
                } else {
                    Isometry3::from_parts(
                        Default::default(),
                        UnitQuaternion::from_axis_angle(&d.axis, v),
                    )
                };
            }
            frames.push(at);
        }
        frames
    }

    /// No goal farther away than this can be reached.
    pub fn reach(&self) -> f64 {
        self.joints
            .iter()
            .map(|j| j.origin.translation.vector.norm())
            .sum()
    }

    /// For each joint that moves, in the order of `limits`: which of
    /// [`Self::frames`] it is, and whether it slides instead of turning.
    pub fn moving(&self) -> Vec<(usize, bool)> {
        (self.joints.iter().enumerate())
            .filter_map(|(i, j)| Some((i, j.drive.as_ref()?.slides)))
            .collect()
    }

    pub fn tool(&self, q: &[f64]) -> Isometry3<f64> {
        *self.frames(q).last().expect("a chain has joints")
    }

    /// The pose of the tool link, for a chain made by `of`: where the tool
    /// is fixed, before its tool point.
    pub fn tool_link(&self, q: &[f64]) -> Isometry3<f64> {
        let frames = self.frames(q);
        frames[frames.len().saturating_sub(2)]
    }

    fn jacobian(&self, frames: &[Isometry3<f64>]) -> Jacobian {
        let tool = frames
            .last()
            .expect("a chain has joints")
            .translation
            .vector;
        let mut jac = Jacobian::zeros(self.limits.len());
        let mut col = 0;
        for (j, f) in self.joints.iter().zip(frames) {
            let Some(d) = &j.drive else { continue };
            let axis = f.rotation * d.axis.into_inner();
            let (lin, ang) = if d.slides {
                (axis, Vector3::zeros())
            } else {
                (axis.cross(&(tool - f.translation.vector)), axis)
            };
            jac.fixed_view_mut::<3, 1>(0, col).copy_from(&lin);
            jac.fixed_view_mut::<3, 1>(3, col).copy_from(&ang);
            col += 1;
        }
        jac
    }

    /// Joint values that bring the tool to `goal`, as close to `from` as can be
    /// found, or `None` if the goal cannot be reached. It searches from `from`
    /// and from random points, until `PATIENCE` of them in a row find nothing
    /// nearer.
    pub fn solve(
        &self,
        goal: &Pose,
        from: &[f64],
        ok: impl Fn(&[f64]) -> bool,
    ) -> Option<Vec<f64>> {
        let distance = |q: &[f64]| -> f64 {
            q.iter()
                .zip(from)
                .map(|(a, b)| (a - b).abs())
                .fold(0.0, f64::max)
        };
        // A fixed random sequence: the same goal always gives the same motion.
        let mut seed = 1u64;
        let mut random = || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (seed >> 33) as f64 / (1u64 << 31) as f64
        };
        let mut best: Option<Vec<f64>> = None;
        // Attempts in a row since the best was found.
        let mut dry = 0;
        for attempt in 0..ATTEMPTS {
            if best.is_some() && dry >= PATIENCE {
                break;
            }
            dry += 1;
            let start: Vec<f64> = if attempt == 0 {
                from.to_vec()
            } else {
                self.limits
                    .iter()
                    .map(|l| {
                        let (lo, hi) = (l.min.max(-3.1), l.max.min(3.1));
                        lo + (hi - lo) * random()
                    })
                    .collect()
            };
            if let Some(q) = self.descend(goal, start)
                && ok(&q)
                && best.as_ref().is_none_or(|b| distance(&q) < distance(b))
            {
                // Found from `from` itself and hardly away from it: no other
                // can be nearer by more than that.
                if attempt == 0 && distance(&q) < NEAR {
                    return Some(q);
                }
                best = Some(q);
                dry = 0;
            }
        }
        best
    }

    /// Joint values near `from` that bring the tool to `goal`, searched from
    /// `from` only: for small steps, such as along a straight line.
    pub fn solve_near(&self, goal: &Pose, from: &[f64]) -> Option<Vec<f64>> {
        self.descend(goal, from.to_vec())
    }

    /// Damped least squares from one starting point.
    fn descend(&self, goal: &Pose, mut q: Vec<f64>) -> Option<Vec<f64>> {
        let [x, y, z, w] = goal.orientation;
        let rot = goal
            .has_orientation()
            .then(|| UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(w, x, y, z)));
        for _ in 0..150 {
            let frames = self.frames(&q);
            let tool = frames.last().expect("a chain has joints");
            let lin = Vector3::from(goal.position) - tool.translation.vector;
            let ang = rot.map_or(Vector3::zeros(), |r| {
                (r * tool.rotation.inverse()).scaled_axis()
            });
            if lin.norm() < 1e-4 && ang.norm() < 1e-3 {
                return Some(q);
            }
            let mut err = Vector6::zeros();
            err.fixed_rows_mut::<3>(0)
                .copy_from(&lin.cap_magnitude(0.2));
            err.fixed_rows_mut::<3>(3)
                .copy_from(&ang.cap_magnitude(0.5));
            let mut jac = self.jacobian(&frames);
            if rot.is_none() {
                jac.rows_mut(3, 3).fill(0.0);
            }
            let damping = 1e-4 + 0.05 * err.norm_squared();
            let a = jac.clone() * jac.transpose() + Matrix6::identity() * damping;
            let step: DVector<f64> = jac.transpose() * a.cholesky()?.solve(&err);
            for ((q, s), l) in q.iter_mut().zip(step.iter()).zip(&self.limits) {
                *q = (*q + s.clamp(-0.5, 0.5)).clamp(l.min, l.max);
            }
        }
        None
    }
}

/// From the tool link to a tool's point.
fn tool_point(tool: &Tool) -> Isometry3<f64> {
    let [roll, pitch, yaw] = tool.rotation;
    Isometry3::from_parts(
        Translation3::from(Vector3::from(tool.offset)),
        UnitQuaternion::from_euler_angles(roll, pitch, yaw),
    )
}

/// Every link of a robot, side branches such as gripper fingers included.
pub struct Skeleton {
    /// The URDF's links and where they are when all joints are at 0.
    steps: Vec<Step>,
    links: usize,
}

struct Step {
    parent: usize,
    child: usize,
    origin: Isometry3<f64>,
    drive: Option<Drive>,
    name: String,
}

impl Step {
    /// How the joint places its child link on itself, at the value that
    /// `value` gives, which is asked only of a joint that moves.
    fn motion(&self, value: impl FnOnce() -> f64) -> Isometry3<f64> {
        match &self.drive {
            None => Isometry3::identity(),
            Some(d) if d.slides => {
                let shift = d.axis.into_inner() * value();
                Isometry3::from_parts(shift.into(), Default::default())
            }
            Some(d) => {
                let turn = UnitQuaternion::from_axis_angle(&d.axis, value());
                Isometry3::from_parts(Default::default(), turn)
            }
        }
    }
}

impl Skeleton {
    pub fn new(robot: &urdf_rs::Robot) -> anyhow::Result<Self> {
        let index = |name: &str| {
            let i = robot.links.iter().position(|l| l.name == name);
            i.with_context(|| format!("the URDF has no link '{name}'"))
        };
        let mut open: Vec<Step> = Vec::new();
        for j in &robot.joints {
            let [r, p, y] = j.origin.rpy.0;
            let slides = match j.joint_type {
                JointType::Revolute | JointType::Continuous => Some(false),
                JointType::Prismatic => Some(true),
                _ => None,
            };
            let axis = Unit::try_new(Vector3::from(j.axis.xyz.0), 1e-9);
            open.push(Step {
                parent: index(&j.parent.link)?,
                child: index(&j.child.link)?,
                origin: Isometry3::from_parts(
                    Vector3::from(j.origin.xyz.0).into(),
                    UnitQuaternion::from_euler_angles(r, p, y),
                ),
                drive: slides
                    .zip(axis)
                    .map(|(slides, axis)| Drive { axis, slides }),
                name: j.name.clone(),
            });
        }
        // Parents first.
        let children: Vec<usize> = open.iter().map(|s| s.child).collect();
        let mut known: Vec<bool> = (0..robot.links.len())
            .map(|l| !children.contains(&l))
            .collect();
        let mut steps = Vec::new();
        while !open.is_empty() {
            let (ready, rest): (Vec<_>, Vec<_>) = open.into_iter().partition(|s| known[s.parent]);
            ensure!(!ready.is_empty(), "the URDF's joints form a loop");
            ready.iter().for_each(|s| known[s.child] = true);
            steps.extend(ready);
            open = rest;
        }
        Ok(Self {
            steps,
            links: robot.links.len(),
        })
    }

    /// The pose of every link, in the order of the URDF.
    pub fn poses(&self, value: impl Fn(&str) -> f64) -> Vec<Isometry3<f64>> {
        self.poses_by(|i| value(&self.steps[i].name))
    }

    /// The same, with the value of each joint by its place in `names`, which
    /// is quicker.
    pub fn poses_by(&self, value: impl Fn(usize) -> f64) -> Vec<Isometry3<f64>> {
        let mut out = Vec::new();
        self.poses_into(value, &mut out);
        out
    }

    /// The same, into `out`, whose room is kept from call to call.
    pub(crate) fn poses_into(&self, value: impl Fn(usize) -> f64, out: &mut Vec<Isometry3<f64>>) {
        out.clear();
        out.resize(self.links, Isometry3::identity());
        for (i, s) in self.steps.iter().enumerate() {
            out[s.child] = out[s.parent] * s.origin * s.motion(|| value(i));
        }
    }

    /// The joints from a root link down to `link`, in the order that
    /// `poses_by` counts them: those that place it. Empty for a root. Where
    /// two joints have the same child, the first counts.
    pub fn chain_to(&self, link: usize) -> Vec<usize> {
        let mut chain = Vec::new();
        let mut at = link;
        while let Some(i) = self.steps.iter().position(|s| s.child == at) {
            chain.push(i);
            at = self.steps[i].parent;
        }
        chain.reverse();
        chain
    }

    /// Where the link at the end of `chain`, from `chain_to`, is with the
    /// joints at `value`: exactly where `poses_by` puts it, unless two joints
    /// have the same child, but without placing the other links.
    pub fn pose_along(&self, chain: &[usize], value: impl Fn(usize) -> f64) -> Isometry3<f64> {
        let mut at = Isometry3::identity();
        // In the order and the way that `poses_into` multiplies them.
        for &i in chain {
            let s = &self.steps[i];
            at = at * s.origin * s.motion(|| value(i));
        }
        at
    }

    /// The names of the joints, in the order that `poses_by` counts them.
    pub fn names(&self) -> impl Iterator<Item = &str> {
        self.steps.iter().map(|s| s.name.as_str())
    }

    /// Parent and child link of every joint, and whether it moves.
    pub fn joints(&self) -> impl Iterator<Item = (usize, usize, bool)> + '_ {
        self.steps
            .iter()
            .map(|s| (s.parent, s.child, s.drive.is_some()))
    }

    /// Whether each joint slides, in the order of `joints`.
    pub fn slides(&self) -> impl Iterator<Item = bool> + '_ {
        (self.steps.iter()).map(|s| s.drive.as_ref().is_some_and(|d| d.slides))
    }

    /// How far each joint is from its parent link's frame, in metres, in the
    /// order of `joints`.
    pub fn offsets(&self) -> impl Iterator<Item = f64> + '_ {
        let length = |s: &Step| s.origin.translation.vector.norm();
        self.steps.iter().map(length)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An arm of one joint, whose limits are `lower` and `upper`.
    fn arm(lower: &str, upper: &str) -> anyhow::Result<Chain> {
        let urdf = format!(
            "<robot name=\"one\">\
             <link name=\"base\"/><link name=\"tool\"/>\
             <joint name=\"turn\" type=\"revolute\">\
             <parent link=\"base\"/><child link=\"tool\"/><axis xyz=\"0 0 1\"/>\
             <limit lower=\"{lower}\" upper=\"{upper}\" effort=\"1\" velocity=\"1\"/>\
             </joint></robot>"
        );
        Chain::from_robot(&urdf_rs::read_from_string(&urdf)?, "tool")
    }

    /// Each link placed along its chain alone is exactly where placing
    /// every link puts it.
    #[test]
    fn a_link_along_its_chain_is_where_all_links_put_it() -> anyhow::Result<()> {
        let urdf = "<robot name=\"two\">\
             <link name=\"base\"/><link name=\"upper\"/><link name=\"tool\"/>\
             <joint name=\"lift\" type=\"revolute\">\
             <parent link=\"base\"/><child link=\"upper\"/>\
             <origin xyz=\"0 0.1 0.3\" rpy=\"0.1 0.2 0.3\"/><axis xyz=\"0 1 0\"/>\
             <limit lower=\"-2\" upper=\"2\" effort=\"1\" velocity=\"1\"/></joint>\
             <joint name=\"reach\" type=\"prismatic\">\
             <parent link=\"upper\"/><child link=\"tool\"/>\
             <origin xyz=\"0.2 0 0\"/><axis xyz=\"1 0 0\"/>\
             <limit lower=\"0\" upper=\"1\" effort=\"1\" velocity=\"1\"/></joint></robot>";
        let skeleton = Skeleton::new(&urdf_rs::read_from_string(urdf)?)?;
        let value = |i: usize| 0.4 + 0.3 * i as f64;
        let all = skeleton.poses_by(value);
        assert_eq!(all.len(), 3);
        for (link, pose) in all.iter().enumerate() {
            let chain = skeleton.chain_to(link);
            assert_eq!(chain.len(), link);
            assert_eq!(skeleton.pose_along(&chain, value), *pose);
        }
        Ok(())
    }

    #[test]
    fn a_joint_without_a_value_stands_at_zero() -> anyhow::Result<()> {
        let chain = arm("-1", "1")?;
        assert_eq!(chain.tool(&[]), chain.tool(&[0.0]));
        Ok(())
    }

    #[test]
    fn a_joint_whose_limits_are_the_wrong_way_round_is_an_error() {
        assert!(arm("-1", "1").is_ok());
        let Err(wrong) = arm("1", "-1") else {
            panic!("no error");
        };
        assert!(wrong.to_string().contains("joint 'turn'"), "{wrong}");
    }
}
