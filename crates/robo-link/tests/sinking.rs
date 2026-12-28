//! How far a real walking robot's body went down, which the brain needs to
//! aim an arm that it carries.

use robo_link::Sinking;

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-9
}

#[test]
fn a_robot_that_does_not_tell_goes_down_evenly() {
    // 0.16 m in 2 s.
    let mut body = Sinking::new(0.16, 2.0);
    assert_eq!(body.follow(false, true, None, 0.0), 0.0);
    // Told to sit: halfway after a second, and all the way after two.
    assert!(close(body.follow(true, false, None, 1.0), 0.08));
    assert_eq!(body.follow(true, false, None, 2.0), 0.16);
    // No further, however long it sits.
    assert_eq!(body.follow(true, true, None, 100.0), 0.16);
    // And up again the same way.
    assert!(close(body.follow(false, false, None, 100.5), 0.12));
    assert_eq!(body.follow(false, false, None, 102.0), 0.0);
    assert_eq!(body.follow(false, true, None, 103.0), 0.0);
}

#[test]
fn a_robot_that_reports_its_height_is_measured() {
    let mut body = Sinking::new(0.16, 2.0);
    // It stands with its body 0.3 m up, and sits down to 0.1 m: more than
    // its file says.
    assert_eq!(body.follow(false, true, Some(0.3), 0.0), 0.0);
    assert!(close(body.follow(true, false, Some(0.25), 0.1), 0.05));
    assert!(close(body.follow(true, true, Some(0.1), 0.2), 0.2));
    // Without a word for a while, it goes on from there, toward its file's
    // drop.
    assert!(close(body.follow(true, true, None, 0.3), 0.192));
    assert!(close(body.follow(false, false, Some(0.2), 0.4), 0.1));
    assert_eq!(body.follow(false, true, Some(0.31), 0.5), 0.0);
}

#[test]
fn a_robot_that_sat_before_it_was_heard_goes_by_its_file() {
    // Its height when it stands is not known yet.
    let mut body = Sinking::new(0.2, 1.0);
    assert_eq!(body.follow(true, true, Some(0.1), 0.0), 0.0);
    assert!(close(body.follow(true, true, Some(0.1), 0.5), 0.1));
    assert_eq!(body.follow(true, true, Some(0.1), 1.0), 0.2);
    // Once it has stood, it is measured.
    assert_eq!(body.follow(false, true, Some(0.35), 5.0), 0.0);
    assert!(close(body.follow(true, true, Some(0.2), 6.0), 0.15));
}

#[test]
fn a_new_robot_file_keeps_it_down() {
    let mut body = Sinking::new(0.2, 1.0);
    body.follow(true, true, None, 0.0);
    assert_eq!(body.follow(true, true, None, 2.0), 0.2);
    // Sitting lower now: it goes on down from where it is.
    body.sit_by(0.4, 1.0);
    assert!(close(body.follow(true, true, None, 2.25), 0.3));
    assert_eq!(body.follow(true, true, None, 3.0), 0.4);
}
