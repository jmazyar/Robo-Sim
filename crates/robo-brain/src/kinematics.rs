//! Forward and inverse kinematics for any serial arm described by a URDF.

use anyhow::{Context, bail, ensure};
use nalgebra::{
    DVector, Dyn, Isometry3, Matrix6, OMatrix, Translation3, U6, Unit, UnitQuaternion, Vector3,
    Vector6,
};
use robo_msgs::Pose;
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

impl Chain {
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
                    limits.push(JointLimit {
                        name: j.name.clone(),
                        min: if endless {
                            f64::NEG_INFINITY
                        } else {
                            j.limit.lower
                        },
                        max: if endless {
                            f64::INFINITY
                        } else {
                            j.limit.upper
                        },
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

    /// The pose of every joint, and of the tool as the last element.
    pub fn frames(&self, q: &[f64]) -> Vec<Isometry3<f64>> {
        let mut at = Isometry3::identity();
        let mut q = q.iter();
        let mut frames = Vec::with_capacity(self.joints.len());
        for j in &self.joints {
            at *= j.origin;
            if let Some(d) = &j.drive {
                let v = *q.next().expect("one value per moving joint");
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

    pub fn tool(&self, q: &[f64]) -> Isometry3<f64> {
        *self.frames(q).last().expect("a chain has joints")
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
    /// found, or `None` if the goal cannot be reached.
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
        for attempt in 0..60 {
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
                best = Some(q);
            }
        }
        best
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
