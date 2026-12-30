//! Driving with a game controller, as with the Drive pad. The left stick
//! drives ahead and back and turns; the right stick drives sideways, for
//! robots that can, and up and down, for drones. Hold a right trigger, or
//! the right bumper, for full speed. The right button of the four (B on an
//! Xbox controller, the circle on a PlayStation one) stops. It drives a real
//! robot too, within the same speed limits as the Drive pad.

use crate::editor::Editor;
use crate::pad::limits;
use crate::session::Session;
use bevy::prelude::*;
use robo_msgs::Twist;

/// Stick travel below this counts as none, since a stick at rest is often a
/// little off its middle.
const DEAD: f32 = 0.15;
/// The part of the speed limits to drive at, without a trigger held.
const SLOW: f64 = 0.5;

/// Drives the chosen robot with whichever game controller is moved.
pub fn gamepad(
    gamepads: Query<&Gamepad>,
    mut session: ResMut<Session>,
    editor: Res<Editor>,
    mut driving: Local<bool>,
) {
    if gamepads.is_empty() && !*driving {
        return;
    }
    let limits = limits(&session.cfg.kind);
    let usable = !editor.open && session.can_move();
    let (Some(limits), true) = (limits, usable) else {
        if *driving {
            session.manual(None);
            *driving = false;
        }
        return;
    };
    if gamepads.iter().any(|g| g.just_pressed(GamepadButton::East)) {
        session.stop_now();
        *driving = false;
        return;
    }
    let moved = gamepads.iter().find_map(|g| {
        let (left, right) = (g.left_stick(), g.right_stick());
        let sticks = [left.y, -left.x, -right.x, right.y].map(off_middle);
        sticks
            .iter()
            .any(|v| *v != 0.0)
            .then_some((sticks, fast(g)))
    });
    match moved {
        Some(([ahead, turn, left, up], fast)) => {
            let speed = if fast { 1.0 } else { SLOW };
            session.manual(Some(Twist {
                linear: [
                    speed * limits.ahead * ahead,
                    speed * limits.aside * left,
                    speed * limits.climb * up,
                ],
                angular: [0.0, 0.0, speed * limits.turn * turn],
            }));
            *driving = true;
        }
        None if *driving => {
            session.manual(None);
            *driving = false;
        }
        None => {}
    }
}

/// How far a stick is moved, from -1 to 1, and 0 inside the dead zone. The
/// rest is stretched, so that driving starts gently at its edge.
fn off_middle(v: f32) -> f64 {
    let v = v.clamp(-1.0, 1.0);
    if v.abs() < DEAD {
        return 0.0;
    }
    f64::from(v.signum() * (v.abs() - DEAD) / (1.0 - DEAD))
}

/// Whether a trigger or the right bumper is held, for full speed.
fn fast(g: &Gamepad) -> bool {
    let buttons = [GamepadButton::RightTrigger, GamepadButton::RightTrigger2];
    buttons.into_iter().any(|b| g.pressed(b))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_stick_at_rest_does_not_drive() {
        assert_eq!(off_middle(0.1), 0.0);
        assert_eq!(off_middle(-0.14), 0.0);
        assert!((off_middle(1.0) - 1.0).abs() < 1e-6);
        assert!((off_middle(-1.0) + 1.0).abs() < 1e-6);
        assert!(off_middle(0.2) > 0.0 && off_middle(0.2) < 0.1);
    }
}
