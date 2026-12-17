//! `frc::filesystem`: where the program and its deployed files are.

/// `filesystem::GetOperatingDirectory()`: the robot program's directory (`/home/lvuser` on the
/// roboRIO, the current directory in simulation).
pub fn get_operating_directory() -> String {
    if crate::robot_base::is_real() {
        "/home/lvuser".to_string()
    } else {
        std::env::current_dir()
            .map(|p| p.to_string_lossy().into_owned())
            .unwrap_or_else(|_| ".".to_string())
    }
}

/// `filesystem::GetDeployDirectory()`: the files deployed with the program (`src/main/deploy`).
///
/// On the roboRIO: `/home/lvuser/deploy`. In simulation WPILib uses
/// `<operating dir>/src/main/deploy`; the test harness points it at the repo's deploy dir with the
/// `ROBOT_DEPLOY_DIR` environment variable (the Rust tests don't run from the repo root), and this
/// returns that when it is set.
pub fn get_deploy_directory() -> String {
    if crate::robot_base::is_real() {
        return "/home/lvuser/deploy".to_string();
    }
    if let Ok(dir) = std::env::var("ROBOT_DEPLOY_DIR") {
        if !dir.is_empty() {
            return dir;
        }
    }
    format!("{}/src/main/deploy", get_operating_directory())
}
