const TIME_STEP_MS: u64 = 32;
const WHEEL_RADIUS_M: f64 = 0.05;
const FROM_MS_TO_S: f64 = 0.001;
const STEP: u64 = 10;
const ACCELERATION: f64 = 8.0;
const MAX_SPEED: f64 = 2.0;

fn clamp_speed(speed_m_s: f64, max_speed_m_s: f64) -> f64 {
    if speed_m_s > max_speed_m_s {
        max_speed_m_s
    } else {
        speed_m_s
    }
}

fn wheel_angular_velocity(linear_speed: f64, wheel_radius: f64) -> f64 {
    linear_speed / wheel_radius
}

fn main() {
    let mut elapsed_time: u64 = 0;
    let mut speed: f64 = 0.0;
    let speed_step: f64 = ACCELERATION * TIME_STEP_MS as f64 * FROM_MS_TO_S;
    for i in 0..STEP {
        speed = clamp_speed(speed + speed_step, MAX_SPEED);
        elapsed_time += TIME_STEP_MS;
        println!(
            "{} {:.2} {:.2}",
            i + 1,
            elapsed_time as f64 * FROM_MS_TO_S,
            wheel_angular_velocity(speed, WHEEL_RADIUS_M)
        );
    }
}
