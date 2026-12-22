use super::*;

#[test]
fn commands_read_as_one_json_line_each() {
    let key = parse_command(r#"{"cmd":"key","code":"KeyW","down":true}"#);
    assert_eq!(key, Ok(Command::Key { code: "KeyW".into(), down: true }));
    let shot = parse_command(r#"{"cmd":"screenshot","path":"a.png"}"#);
    assert_eq!(shot, Ok(Command::Screenshot { path: "a.png".into() }));
    assert!(parse_command(r#"{"cmd":"set_position","x":1}"#).is_err(), "no command reaches into the game's state");
}

#[test]
fn a_movement_holds_commands_and_a_clip_may_leave_the_mouse_still() {
    let line = r#"{"cmd":"together","steps":[{"cmd":"wait","frames":2},{"cmd":"record","frames":3,"path":"a"}]}"#;
    let clip = Command::Record { frames: 3, path: "a".into(), dx: 0.0, dy: 0.0 };
    assert_eq!(parse_command(line), Ok(Command::Together { steps: vec![Command::Wait { frames: 2 }, clip] }));
}

#[test]
fn stations_are_the_round_of_the_tab_key_from_the_first() {
    let names = round(2, |n| (n + 1) % 3).into_iter().map(|n| format!("5, Station {n}"));
    let benches = Bench::stations("Digit5", names);
    let last = benches.last().map(|b| (b.name.as_str(), b.keys.join(" ")));
    assert_eq!((benches.len(), last), (3, Some(("5-station-1", "Digit5 Tab Tab".to_owned()))));
}
