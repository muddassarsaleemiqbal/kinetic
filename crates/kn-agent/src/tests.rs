use super::*;

#[test]
fn commands_read_as_one_json_line_each() {
    let key = parse_command(r#"{"cmd":"key","code":"KeyW","down":true}"#);
    assert_eq!(key, Ok(Command::Key { code: "KeyW".into(), down: true }));
    let shot = parse_command(r#"{"cmd":"screenshot","path":"a.png"}"#);
    assert_eq!(shot, Ok(Command::Screenshot { path: "a.png".into() }));
    assert!(parse_command(r#"{"cmd":"set_position","x":1}"#).is_err(), "no command reaches into the game's state");
}
