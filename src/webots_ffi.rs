use std::ffi::{c_char, c_double, c_int, c_ushort};

/// `typedef unsigned short WbDeviceTag;`
pub type WbDeviceTag = c_ushort;

unsafe extern "C" {
    /// `int wb_robot_init();`
    pub fn wb_robot_init() -> c_int;

    /// `int wb_robot_step(int duration);` (`duration` en millisecondes)
    pub fn wb_robot_step(duration_ms: c_int) -> c_int;

    /// `void wb_robot_cleanup();`
    pub fn wb_robot_cleanup();

    /// `WbDeviceTag wb_robot_get_device(const char *name);` (0 si le nom est inconnu)
    pub fn wb_robot_get_device(name: *const c_char) -> WbDeviceTag;

    /// `void wb_motor_set_position(WbDeviceTag tag, double position);` (radians pour une roue)
    pub fn wb_motor_set_position(tag: WbDeviceTag, position_rad: c_double);

    /// `void wb_motor_set_velocity(WbDeviceTag tag, double velocity);` (rad/s pour une roue)
    pub fn wb_motor_set_velocity(tag: WbDeviceTag, velocity_rad_s: c_double);

    /// `void wb_distance_sensor_enable(WbDeviceTag tag, int sampling_period);` (en millisecondes)
    pub fn wb_distance_sensor_enable(tag: WbDeviceTag, sampling_period_ms: c_int);

    /// `double wb_distance_sensor_get_value(WbDeviceTag tag);` (NaN avant la première mesure)
    pub fn wb_distance_sensor_get_value(tag: WbDeviceTag) -> c_double;
}
