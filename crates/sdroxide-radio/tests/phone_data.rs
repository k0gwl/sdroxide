//! The session's phone-on-DATA switch (`Command::SetPhoneData`), for remote
//! voice: voice arriving at a CAT rig's data input stays on it across SSB band
//! changes.
//!
//! The serial thread does the USB → USB-D mapping (unit-tested in
//! `sdroxide-cat`). What the engine owes it is: tell the source, then re-command
//! the current voice sideband so the session starts on the data input rather
//! than at the next band change; send nothing from a mode the switch does not
//! speak for; ignore it on a radio that has no such switch; and publish it in
//! the state so a remote client and rigctld can read it back.

use std::sync::{Arc, Mutex};
use std::time::Duration;

use sdroxide_radio::{Complex32, EngineConfig, IqSource, Result, start_engine};
use sdroxide_types::{Command, DeviceCaps, Mode, RadioEvent, RxId};

const RATE: f64 = 24_000.0;
const DIAL: f64 = 14_250_000.0;

/// What the source was told, in order.
#[derive(Debug, Clone, PartialEq)]
enum Told {
    Mode(Mode),
    PhoneData(bool),
}

struct MockRig {
    center: f64,
    /// `None` for a front end without the switch.
    phone_data: Option<bool>,
    told: Arc<Mutex<Vec<Told>>>,
}

impl IqSource for MockRig {
    fn sample_rate(&self) -> f64 {
        RATE
    }
    fn center_hz(&self) -> f64 {
        self.center
    }
    fn set_center_hz(&mut self, hz: f64) -> Result<()> {
        self.center = hz;
        Ok(())
    }
    fn read(&mut self, buf: &mut [Complex32]) -> Result<usize> {
        std::thread::sleep(Duration::from_millis(5));
        let n = buf.len().min(512);
        buf[..n].fill(Complex32::new(0.0, 0.0));
        Ok(n)
    }
    fn describe(&self) -> String {
        "mock CAT rig".into()
    }
    fn commands_rx_mode(&self) -> bool {
        true
    }
    fn set_control_mode(&mut self, mode: Mode) -> Result<()> {
        self.told.lock().unwrap().push(Told::Mode(mode));
        Ok(())
    }
    fn phone_data(&self) -> Option<bool> {
        self.phone_data
    }
    fn set_phone_data(&mut self, on: bool) {
        if self.phone_data.is_some() {
            self.phone_data = Some(on);
        }
        self.told.lock().unwrap().push(Told::PhoneData(on));
    }
}

fn caps() -> DeviceCaps {
    DeviceCaps {
        driver: "mock".into(),
        label: "mock".into(),
        rx_channels: 1,
        sample_rates: vec![RATE],
        freq_ranges_rx: vec![(0.0, 1_000_000_000.0)],
        ..DeviceCaps::default()
    }
}

/// Start in `start`, then run `cmds`. Returns what the source was told after
/// the start, and the last `phone_data` the engine published.
fn run(has_switch: bool, start: Mode, cmds: &[Command]) -> (Vec<Told>, Option<bool>) {
    let told = Arc::new(Mutex::new(Vec::new()));
    let mut h = start_engine(
        Box::new(MockRig {
            center: DIAL,
            phone_data: has_switch.then_some(false),
            told: Arc::clone(&told),
        }),
        caps(),
        EngineConfig { tx_ham_only: false, ..Default::default() },
    );
    let thread = h.thread.take();

    std::thread::sleep(Duration::from_millis(150));
    h.cmd_tx.send(Command::SetMode { rx: RxId::Main, mode: start }).unwrap();
    std::thread::sleep(Duration::from_millis(150));
    told.lock().unwrap().clear();

    for c in cmds {
        h.cmd_tx.send(c.clone()).unwrap();
    }
    std::thread::sleep(Duration::from_millis(300));

    let mut published = None;
    while let Ok(ev) = h.event_rx.try_recv() {
        if let RadioEvent::State(s) = ev {
            published = s.phone_data;
        }
    }
    let out = told.lock().unwrap().clone();
    drop(h.cmd_tx);
    if let Some(t) = thread {
        let _ = t.join();
    }
    (out, published)
}

/// In USB, turning it on tells the source and then re-commands USB — which the
/// serial thread now sends as USB-D — so the data input is live at once.
#[test]
fn turning_it_on_in_usb_moves_the_rig_now() {
    let (told, published) = run(true, Mode::Usb, &[Command::SetPhoneData(true)]);
    let set = told.iter().position(|t| *t == Told::PhoneData(true));
    let usb = told.iter().position(|t| *t == Told::Mode(Mode::Usb));
    assert!(set.is_some() && usb.is_some() && set < usb, "switch, then the mode: {told:?}");
    assert_eq!(published, Some(true));
}

/// And off again goes back the same way, as the plain sideband.
#[test]
fn turning_it_off_moves_the_rig_back() {
    let (told, published) =
        run(true, Mode::Usb, &[Command::SetPhoneData(true), Command::SetPhoneData(false)]);
    let last_set = told.iter().rposition(|t| *t == Told::PhoneData(false));
    let last_usb = told.iter().rposition(|t| *t == Told::Mode(Mode::Usb));
    assert!(last_set.is_some() && last_usb > last_set, "switch off, then the mode: {told:?}");
    assert_eq!(published, Some(false));
}

/// CW is not a voice sideband: the switch is remembered for later, and the rig
/// is not touched.
#[test]
fn outside_a_voice_sideband_nothing_is_sent() {
    let (told, published) = run(true, Mode::Cw, &[Command::SetPhoneData(true)]);
    assert_eq!(told, vec![Told::PhoneData(true)]);
    assert_eq!(published, Some(true));
}

/// A front end without the switch ignores the command entirely.
#[test]
fn a_radio_without_the_switch_ignores_it() {
    let (told, published) = run(false, Mode::Usb, &[Command::SetPhoneData(true)]);
    assert!(told.is_empty(), "{told:?}");
    assert_eq!(published, None);
}
