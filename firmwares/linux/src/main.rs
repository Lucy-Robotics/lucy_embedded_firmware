use std::io::Write;
use std::time::{Duration, Instant};

use lucy_embedded_firmware_core::data::LinkState;
use lucy_embedded_firmware_host::shm::{Shm, ShmLink, node_name};
use lucy_embedded_firmware_host::signal::{install_stop_handler, stop_requested};
use lucy_embedded_firmware_telemetry::loop_timer::Pace;

mod resources;

mod maintenance;

mod board;
use board::init;

mod config;
mod maintenance_handler;
mod status_report;
#[cfg(test)]
mod test_support;
mod usb_port;
use config::{Telemetry, get_robot, robot_release, robot_tick, set_position_gains};
use maintenance_handler::handle_maintenance;

const ADAPTER_REFRESH_TICKS: u64 = 100;
const SHM_RETRY_TICKS: u64 = 20;

fn main() {
    let node = node_name();
    let mut shm_link = ShmLink::new(&node);
    let mut ass: Option<Shm> = None;

    let mut robot = get_robot();
    let mut board = init();
    let mut telemetry = Telemetry::default();

    // Control must keep working without it: only calibration needs this socket.
    let socket = maintenance::socket_path(&node);
    let mut maintenance_server = match maintenance::Server::bind(&socket) {
        Ok(server) => Some(server),
        Err(e) => {
            let _ = writeln!(
                std::io::stderr(),
                "Warning: no maintenance socket at {}: {e}",
                socket.display()
            );
            None
        }
    };

    install_stop_handler();

    let mut last_command_seq = 0;

    let epoch = Instant::now();
    let now_us = || epoch.elapsed().as_micros() as u32;
    let mut tick_count: u64 = 0;
    let mut faulted = false;
    let mut gains_set = false;

    while !stop_requested() {
        if let Some(report) = telemetry.loop_timer.begin(now_us()) {
            let _ = writeln!(std::io::stdout(), "Loop timing: {report}");
        }

        if ass.is_none()
            && tick_count.is_multiple_of(SHM_RETRY_TICKS)
            && let Some(attached) = shm_link.try_attach()
        {
            last_command_seq = command_seq(&attached);
            ass = Some(attached);
        }

        if let Some(ass) = ass.as_ref() {
            let command_seq = command_seq(ass);
            if command_seq.is_multiple_of(2) && command_seq != last_command_seq {
                robot.sync_write_shm(ass);
                last_command_seq = command_seq;
            }
        }

        if !board.connected() && tick_count.is_multiple_of(ADAPTER_REFRESH_TICKS) {
            board.refresh();
        }

        robot_tick(tick_count, &mut robot, &mut board, &mut telemetry);

        if !board.connected() {
            gains_set = false;
        } else if !gains_set && tick_count.is_multiple_of(ADAPTER_REFRESH_TICKS) {
            gains_set = set_position_gains(&mut board);
        }

        if let Some(ass) = ass.as_mut() {
            ass.header().set_link_state(if board.connected() {
                LinkState::Connected
            } else {
                LinkState::Disconnected
            });
            ass.header().beat();
            ass.header()
                .state_seq
                .fetch_add(1, core::sync::atomic::Ordering::SeqCst);
            robot.sync_read_shm(ass);
            ass.header()
                .state_seq
                .fetch_add(1, core::sync::atomic::Ordering::SeqCst);
        }

        if robot.faulted() != faulted {
            faulted = robot.faulted();
            let _ = writeln!(
                std::io::stderr(),
                "Warning: protection {}",
                if faulted {
                    "tripped, torque held off"
                } else {
                    "released"
                }
            );
        }

        if let Some(server) = maintenance_server.as_mut() {
            server.poll(|request| handle_maintenance(request, &robot, &mut board, &telemetry));
        }

        if stop_requested() {
            break;
        }

        match telemetry.loop_timer.end(now_us()) {
            Pace::Wait(us) => std::thread::sleep(Duration::from_micros(us.into())),
            Pace::Late(us) => {
                let _ = writeln!(
                    std::io::stderr(),
                    "Warning: tick took longer than expected {:?}",
                    Duration::from_micros(us.into())
                );
            }
        }
        tick_count += 1;
    }

    robot_release(&mut board);
    if let Some(ass) = ass {
        ass.header().set_link_state(LinkState::Disconnected);
    }
}

fn command_seq(ass: &Shm) -> u64 {
    ass.header()
        .command_seq
        .load(core::sync::atomic::Ordering::SeqCst)
}
