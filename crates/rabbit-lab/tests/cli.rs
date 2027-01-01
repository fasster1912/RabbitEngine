use std::process::Command;

#[test]
fn help_describes_the_stdio_contract() {
    for flag in ["help", "-h", "--help"] {
        let output = Command::new(env!("CARGO_BIN_EXE_rabbit-lab"))
            .arg(flag)
            .output()
            .unwrap();
        assert!(output.status.success());
        assert!(output.stderr.is_empty());
        let text = String::from_utf8(output.stdout).unwrap();
        assert!(text.contains("Usage: rabbit-lab"));
        assert!(text.contains("stdout reserved for MCP"));
    }
}

#[test]
fn invalid_flags_leave_stdout_empty() {
    for (mode, flag, expected) in [
        ("bench", "--frmaes", "unexpected argument --frmaes"),
        ("compare", "--frames", "unexpected argument --frames"),
        ("view", "--width", "--width requires a value"),
        ("mcp", "--verbose", "mcp takes no flags"),
    ] {
        let output = Command::new(env!("CARGO_BIN_EXE_rabbit-lab"))
            .args([mode, flag])
            .output()
            .unwrap();
        assert!(!output.status.success());
        assert!(output.stdout.is_empty());
        let error = String::from_utf8(output.stderr).unwrap();
        assert!(error.contains(expected), "{error}");
    }
}
