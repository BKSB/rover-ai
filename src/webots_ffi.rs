use std::ffi::c_int;

unsafe extern "C" {
    /// `int wb_robot_init();`
    pub fn wb_robot_init() -> c_int;

    /// `int wb_robot_step(int duration);` (`duration` en millisecondes)
    pub fn wb_robot_step(duration_ms: c_int) -> c_int;

    /// `void wb_robot_cleanup();`
    pub fn wb_robot_cleanup();
}
