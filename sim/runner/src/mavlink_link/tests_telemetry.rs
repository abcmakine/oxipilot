// SPDX-License-Identifier: BSD-3-Clause
//! What the SITL sends: heartbeats over UDP, the pre-arm report, the height.

use super::*;

#[test]
fn heartbeat_arrives_over_udp() {
    let gcs = UdpSocket::bind("127.0.0.1:0").unwrap();
    gcs.set_read_timeout(Some(StdDuration::from_secs(5)))
        .unwrap();
    let addr = gcs.local_addr().unwrap();
    let h = std::thread::spawn(move || {
        run(Sim::new(SimConfig::default()), addr, false, Some(2.0), None)
    });
    let mut buf = [0u8; 512];
    let (n, _) = gcs.recv_from(&mut buf).expect("no datagram arrived");
    let f = decode_all(&[buf[..n].to_vec()]);
    assert!(
        f.iter().any(|x| x.parse::<Heartbeat>().is_some()),
        "no heartbeat in the first datagram: {f:?}"
    );
    h.join().unwrap().unwrap();
}

#[test]
fn the_sitl_sends_the_boards_pre_arm_report() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    // Throttle up: an arm request would be refused.
    let f = run_for(&mut sim, &mut br, 6.0, joystick(0, 0, 600));
    let st = last_of::<oxi_mavlink::SysStatus>(&f).expect("no SYS_STATUS");
    let always = oxi_mavlink::SysStatus::SENSOR_AHRS | oxi_mavlink::SysStatus::SENSOR_PREARM_CHECK;
    let imu = oxi_mavlink::SysStatus::SENSOR_GYRO | oxi_mavlink::SysStatus::SENSOR_ACCEL;
    let rc = oxi_mavlink::SysStatus::SENSOR_RC_RECEIVER;
    assert_eq!(
        st.onboard_control_sensors_present & (always | imu | rc),
        always | imu | rc
    );
    // The estimate is good, the IMU and the sticks healthy; the arm check not.
    let health = st.onboard_control_sensors_health;
    assert_ne!(health & oxi_mavlink::SysStatus::SENSOR_AHRS, 0);
    assert_eq!(health & (imu | rc), imu | rc);
    assert_eq!(health & oxi_mavlink::SysStatus::SENSOR_PREARM_CHECK, 0);
    let t = texts(&f);
    assert_eq!(
        t.first().map(String::as_str),
        Some("Oxipilot ready, reset: power-on")
    );
    assert!(t.iter().any(|x| x == "prearm: throttle not low"), "{t:?}");
    // Throttle down: the check passes and the line stops.
    let f = run_for(&mut sim, &mut br, 3.0, joystick(0, 0, 0));
    let st = last_of::<oxi_mavlink::SysStatus>(&f).expect("no SYS_STATUS");
    assert_ne!(
        st.onboard_control_sensors_health & oxi_mavlink::SysStatus::SENSOR_PREARM_CHECK,
        0
    );
    let late: Vec<_> = texts(&f[f.len() / 2..]);
    assert!(late.iter().all(|x| !x.starts_with("prearm:")), "{late:?}");
}

#[test]
fn the_height_message_comes_only_with_a_valid_height() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    let f = run_for(&mut sim, &mut br, 5.0, joystick(0, 0, 0));
    let n = f
        .iter()
        .filter(|x| x.parse::<oxi_mavlink::LocalPositionNed>().is_some())
        .count();
    // 5 Hz once the height is valid (a few hundred ms after start).
    assert!((15..=25).contains(&n), "{n} height messages in 5 s");
    let p = last_of::<oxi_mavlink::LocalPositionNed>(&f).expect("no height");
    assert!(p.z.abs() < 0.5, "on the ground: z {}", p.z);
}
