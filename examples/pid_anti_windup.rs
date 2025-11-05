use advanced_pid::{prelude::*, AntiWindup, Pid, PidConfig};

fn main() {
    let config = PidConfig::new(0.3, 0.8, 0.0)
        .with_limits(-1.0, 1.0)
        .with_anti_windup(AntiWindup::Conditional);
    let mut pid = Pid::new(config);

    println!("Driving beyond output limits:");
    for _ in 0..5 {
        println!("{:5.2}", pid.update(5.0, 0.0, 1.0));
    }

    println!("Set point released:");
    println!("{:5.2}", pid.update(0.0, 0.0, 1.0));
}
