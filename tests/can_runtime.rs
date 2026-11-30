//! In-memory bus exercising the public hardware entry points without a CAN device.
mod common;
#[path = "common/firefly.rs"]
mod firefly;
use async_trait::async_trait;
use can_transport::{CanBus, CanCapabilities, CanFilter, CanFrame, CanIoError, CanRx};
use hex_arm::{
    AxisLimits, CartesianTarget, IkOptions, Point3,
    hardware::{ArmBus, AxisControl, BusConfig, Direction, ExternalReference, PdoProfile},
};
use hex_motor::meow_motor::{
    CompressedMitTarget, FactoryDataError, MeowFactoryCalibration, PRODUCT_CODE_4342, VENDOR_ID,
    build_compressed_mit_setup_sdo_writes, compressed_mit_rpdo1_recipe, factory_crc16,
    mode_rpdo2_recipe,
};
use std::{
    collections::HashMap,
    sync::{Arc, Mutex},
    time::Duration,
};
use tokio::sync::broadcast;

const NODES: [u8; 3] = [1, 2, 15];
struct Plant {
    nmt: Vec<u8>,
    mode: Vec<u8>,
    rev: Vec<f64>,
    velocity: Vec<f64>,
    abort_reads: Vec<(u8, u16, u8)>,
    abort_write_once: Option<(u8, u16, u8)>,
    ignore_write_once: Option<(u8, u16, u8)>,
    suppress_tool_reply: Option<(u16, bool, tokio::sync::oneshot::Sender<usize>)>,
    suppress_tool_status: bool,
    od: HashMap<(u8, u16, u8), Vec<u8>>,
    tx: Vec<CanFrame>,
    track_gripper: bool,
    track_arm: bool,
    suppress_position_for: Option<u8>,
}
impl Plant {
    /// Identity-bound calibration with factor 1 and optional asymmetric static friction.
    fn set_factory_calibration(&mut self, id: u8, with_friction: bool) {
        let identity = hex_motor::types::MotorIdentity {
            node_id: id,
            vendor_id: VENDOR_ID,
            product_code: PRODUCT_CODE_4342,
            revision_number: u32::from(id),
            serial_number: u32::from(id),
            product_name: None,
        };
        let mut words = [0x0106_0000, 1, 0, 0x3800, 0, 0, 0];
        if with_friction {
            words[4] = 0x3400_3000; // -0.75 / +0.5 raw N·m
            words[5] = 0x2800_2800; // 0.25 raw N·m in both directions
            words[6] = 0x5c80_3800; // 25 °C, 1 rad/s
        }
        words[0] |= u32::from(factory_crc16(&identity, &words));
        self.od.insert((id, 0x4001, 0), vec![7]);
        for (i, word) in words.into_iter().enumerate() {
            self.od
                .insert((id, 0x4001, i as u8 + 1), word.to_le_bytes().to_vec());
        }
    }

    fn assert_shared_pdo_slot(&self, id: u8, slot: u8, total: u8, host: u8) {
        for recipe in [
            compressed_mit_rpdo1_recipe(slot, total, host).unwrap(),
            mode_rpdo2_recipe(slot, total, host).unwrap(),
        ] {
            let pdo = u16::from(recipe.rpdo_index);
            let mapping = 0x1600 + pdo;
            assert_eq!(
                self.od[&(id, 0x1400 + pdo, 1)],
                u32::from(recipe.cob_id).to_le_bytes()
            );
            assert_eq!(self.od[&(id, mapping, 0)], [recipe.entries.len() as u8]);
            for (i, entry) in recipe.entries.iter().enumerate() {
                assert_eq!(
                    self.od[&(id, mapping, i as u8 + 1)],
                    entry.packed().to_le_bytes()
                );
            }
        }
    }

    fn assert_only_heartbeats_since(&self, start: usize) {
        for frame in &self.tx[start..] {
            assert_eq!(frame.id().raw(), 0x70a);
        }
    }
}
struct Bus {
    nodes: &'static [u8],
    rx: broadcast::Sender<CanFrame>,
    plant: Mutex<Plant>,
}

impl Bus {
    fn new() -> Arc<Self> {
        Self::with_nodes(&NODES)
    }

    fn with_nodes(nodes: &'static [u8]) -> Arc<Self> {
        let (rx, _) = broadcast::channel(2048);
        Arc::new(Self {
            nodes,
            rx,
            plant: Mutex::new(Plant {
                nmt: vec![127; nodes.len()],
                mode: vec![0; nodes.len()],
                rev: vec![0.; nodes.len()],
                velocity: vec![0.; nodes.len()],
                abort_reads: Vec::new(),
                abort_write_once: None,
                ignore_write_once: None,
                suppress_tool_reply: None,
                suppress_tool_status: false,
                od: HashMap::new(),
                tx: Vec::new(),
                track_gripper: false,
                track_arm: false,
                suppress_position_for: None,
            }),
        })
    }
    fn inject(&self, id: u16, b: &[u8], fd: bool) {
        let f = if fd {
            CanFrame::new_fd(id, b, true)
        } else {
            CanFrame::new_data(id, b)
        }
        .unwrap();
        let _ = self.rx.send(f);
    }
    async fn feedback(self: Arc<Self>) {
        let mut t = 0u16;
        loop {
            tokio::time::sleep(Duration::from_millis(4)).await;
            t = t.wrapping_add(4000);
            let mut plant = self.plant.lock().unwrap();
            for (slot, &id) in self.nodes.iter().enumerate() {
                plant.rev[slot] += plant.velocity[slot] * 0.004;
                if id == 15
                    && plant.mode[slot] == 1
                    && plant.track_gripper
                    && let Some(bytes) = plant.od.get(&(id, 0x457a, 0))
                {
                    let target =
                        i32::from_le_bytes(bytes[..].try_into().unwrap()) as f64 / 16777216.;
                    let step = (target - plant.rev[slot]).clamp(-0.02, 0.02);
                    plant.rev[slot] += step;
                }
                self.inject(0x700 + id as u16, &[plant.nmt[slot]], false);
                if plant.nmt[slot] == 5 {
                    let mut p = [0u8; 8];
                    p[..4].copy_from_slice(
                        &((plant.rev[slot] * 16777216.).round() as i32).to_le_bytes(),
                    );
                    p[4..6].copy_from_slice(&t.to_le_bytes());
                    if plant.suppress_position_for != Some(id) {
                        self.inject(0x180 + id as u16, &p, true);
                    }
                    if id != 15 || !plant.suppress_tool_status {
                        self.inject(
                            0x280 + id as u16,
                            &[plant.mode[slot], 0, 0, 30, 0, 30, 0],
                            true,
                        );
                    }
                }
            }
        }
    }
}
struct Receiver {
    filter: CanFilter,
    rx: broadcast::Receiver<CanFrame>,
}
#[async_trait]
impl CanRx for Receiver {
    async fn recv(&mut self) -> Result<CanFrame, CanIoError> {
        loop {
            let f = self.rx.recv().await.map_err(|_| CanIoError::Disconnected)?;
            if self.filter.matches(&f) {
                return Ok(f);
            }
        }
    }
    fn try_recv(&mut self) -> Result<Option<CanFrame>, CanIoError> {
        while let Ok(f) = self.rx.try_recv() {
            if self.filter.matches(&f) {
                return Ok(Some(f));
            }
        }
        Ok(None)
    }
}
#[async_trait]
impl CanBus for Bus {
    async fn subscribe(&self, filter: CanFilter) -> Result<Box<dyn CanRx>, CanIoError> {
        Ok(Box::new(Receiver {
            filter,
            rx: self.rx.subscribe(),
        }))
    }
    fn capabilities(&self) -> CanCapabilities {
        CanCapabilities {
            fd: true,
            max_dlen: 64,
        }
    }
    async fn send(&self, frame: CanFrame) -> Result<(), CanIoError> {
        let cid = frame.id().raw() as u16;
        let b = frame.data();
        let mut p = self.plant.lock().unwrap();
        p.tx.push(frame);
        match cid {
            0 => {
                let i = self.nodes.iter().position(|&id| id == b[1]).unwrap();
                p.nmt[i] = match b[0] {
                    0x80 => 127,
                    1 => 5,
                    _ => panic!("unexpected NMT"),
                };
                self.inject(0x700 + b[1] as u16, &[p.nmt[i]], false);
            }
            0x70a => assert_eq!(b, &[5]),
            0x28a => p.mode[..b.len()].copy_from_slice(b),
            0x18a => {
                assert_eq!(
                    b.len(),
                    8 * self.nodes.iter().filter(|&&id| id != 15).count()
                );
                if p.track_arm {
                    let map = config().mapping;
                    for (i, lane) in b.chunks_exact(8).enumerate() {
                        let pos = f64::from(u16::from_le_bytes([lane[6], lane[7]]));
                        p.rev[i] = f64::from(map.position_min)
                            + pos * f64::from(map.position_max - map.position_min) / 65535.;
                    }
                }
            }
            0x601..=0x67f => {
                let id = (cid - 0x600) as u8;
                let slot = self.nodes.iter().position(|&n| n == id).unwrap();
                let idx = u16::from_le_bytes([b[1], b[2]]);
                let sub = b[3];
                let mut reply = [0u8; 8];
                reply[1..4].copy_from_slice(&b[1..4]);
                if b[0] == 0x40 && p.abort_reads.contains(&(id, idx, sub)) {
                    reply[0] = 0x80;
                    reply[4..8].copy_from_slice(&0x0800_0020u32.to_le_bytes());
                } else if b[0] == 0x40 && idx == 0x4001 && !p.od.contains_key(&(id, idx, sub)) {
                    reply[0] = 0x80;
                    reply[4..8].copy_from_slice(&0x0602_0000u32.to_le_bytes());
                } else if b[0] == 0x40 {
                    let data = match (idx, sub) {
                        (0x1018, 1) => VENDOR_ID.to_le_bytes().to_vec(),
                        (0x1018, 2) => PRODUCT_CODE_4342.to_le_bytes().to_vec(),
                        (0x1018, 3 | 4) => {
                            p.od.get(&(id, idx, sub))
                                .cloned()
                                .unwrap_or_else(|| (id as u32).to_le_bytes().to_vec())
                        }
                        (0x1008, 0) => b"test".to_vec(),
                        (0x2001, 0) => vec![4],
                        (0x2001, 1) => vec![id],
                        (0x2001, 4) => vec![1],
                        (0x2001, 2) => 1_000_000u32.to_le_bytes().to_vec(),
                        (0x2001, 3) => 5_000_000u32.to_le_bytes().to_vec(),
                        (0x4402, 0) => vec![p.mode[slot]],
                        (0x453f, 0) => vec![0; 2],
                        _ => p.od.get(&(id, idx, sub)).cloned().unwrap_or(vec![0; 4]),
                    };
                    reply[0] = 0x43 | ((4 - data.len()) as u8) << 2;
                    reply[4..4 + data.len()].copy_from_slice(&data);
                } else if p.abort_write_once == Some((id, idx, sub)) {
                    p.abort_write_once = None;
                    reply[0] = 0x80;
                    reply[4..8].copy_from_slice(&0x0800_0020u32.to_le_bytes());
                } else if p.ignore_write_once == Some((id, idx, sub)) {
                    p.ignore_write_once = None;
                    reply[0] = 0x60;
                } else {
                    let n = 4 - ((b[0] >> 2) & 3) as usize;
                    p.od.insert((id, idx, sub), b[4..4 + n].to_vec());
                    if idx == 0x4401 {
                        p.mode[slot] = b[4];
                    }
                    reply[0] = 0x60;
                }
                if id == 15
                    && p.suppress_tool_reply
                        .as_ref()
                        .is_some_and(|(index, upload, _)| {
                            idx == *index && (b[0] == 0x40) == *upload
                        })
                {
                    let (_, _, seen) = p.suppress_tool_reply.take().unwrap();
                    seen.send(p.tx.len()).unwrap();
                } else {
                    self.inject(0x580 + id as u16, &reply, false);
                }
            }
            other => panic!("unexpected frame {other:#x}"),
        }
        Ok(())
    }
}
fn config() -> BusConfig {
    let mut c = BusConfig::firefly_y6(Some(15));
    c.arm_nodes = vec![1, 2];
    c
}

#[tokio::test]
async fn commissioning_caches_arm_calibration_by_node_and_refreshes_complete_results() {
    let bus = Bus::new();
    bus.plant.lock().unwrap().set_factory_calibration(1, true);
    let source = tokio::spawn(bus.clone().feedback());
    let mut cfg = config();
    cfg.arm_nodes.reverse();
    let mut hw = ArmBus::new(bus.clone(), cfg).unwrap();
    assert!(hw.cached_factory_calibration(1).is_err());
    hw.initialize().await.unwrap();

    let before = bus.plant.lock().unwrap().tx.len();
    let friction_group = |c: &MeowFactoryCalibration| c.valid().unwrap().friction;
    let friction = friction_group(hw.cached_factory_calibration(1).unwrap()).unwrap();
    assert_eq!(
        (friction.static_pos_raw_nm, friction.static_neg_raw_nm),
        (0.5, 0.75)
    );
    assert!(matches!(
        hw.cached_factory_calibration(2).unwrap(),
        MeowFactoryCalibration::Missing {
            reason: FactoryDataError::ObjectAbsent,
            ..
        }
    ));
    assert!(hw.cached_factory_calibration(15).is_err());
    {
        let mut p = bus.plant.lock().unwrap();
        p.assert_only_heartbeats_since(before);
        assert!(
            !p.tx
                .iter()
                .any(|f| f.id().raw() == 0x60f && f.data()[1..3] == [1, 0x40])
        );
        p.set_factory_calibration(1, false);
    }
    assert!(friction_group(&hw.factory_calibration(1).await.unwrap()).is_none());
    assert_eq!(
        friction_group(hw.cached_factory_calibration(1).unwrap()),
        Some(friction)
    );
    assert!(friction_group(hw.refresh_factory_calibration(1).await.unwrap()).is_none());

    bus.plant
        .lock()
        .unwrap()
        .od
        .insert((1, 0x4001, 2), vec![0; 4]);
    hw.initialize().await.unwrap();
    assert!(matches!(
        hw.cached_factory_calibration(1).unwrap(),
        MeowFactoryCalibration::Missing {
            reason: FactoryDataError::CrcMismatch { .. },
            ..
        }
    ));
    // A motor bootup invalidates the cached record even if the same ID resumes heartbeats.
    bus.inject(0x701, &[0], false);
    tokio::time::timeout(Duration::from_millis(200), async {
        while hw.cached_factory_calibration(1).is_ok() {
            tokio::task::yield_now().await;
        }
    })
    .await
    .unwrap();
    assert!(hw.refresh_factory_calibration(1).await.is_err());
    source.abort();
}

#[tokio::test]
async fn calibration_transport_errors_invalidate_the_whole_session_until_retry() {
    let bus = Bus::new();
    let source = tokio::spawn(bus.clone().feedback());
    let mut hw = ArmBus::new(bus.clone(), config()).unwrap();
    hw.initialize().await.unwrap();
    {
        let mut p = bus.plant.lock().unwrap();
        p.set_factory_calibration(1, true);
        p.abort_reads = vec![(1, 0x4001, 2), (2, 0x4001, 0)];
    }
    let Err(hex_arm::Error::Batch(errors)) = hw.initialize().await else {
        panic!("expected both calibration SDO errors");
    };
    assert_eq!(errors.iter().map(|e| e.0).collect::<Vec<_>>(), [1, 2]);
    for id in [1, 2] {
        assert!(hw.cached_factory_calibration(id).is_err());
    }
    assert!(hw.enable_hold(common::arm(), axes()).await.is_err());
    bus.plant.lock().unwrap().abort_reads.clear();
    hw.initialize().await.unwrap();
    assert!(
        hw.cached_factory_calibration(1)
            .unwrap()
            .valid()
            .unwrap()
            .friction
            .is_some()
    );
    source.abort();
}

#[tokio::test]
async fn commissioning_maps_slots_in_arm_order_and_applies_torque_limits_by_node_id() {
    let bus = Bus::with_nodes(&[1, 2, 3, 4, 5, 6, 15]);
    let source = tokio::spawn(bus.clone().feedback());
    let mut cfg = BusConfig::firefly_y6(Some(15));
    cfg.arm_nodes.reverse();
    cfg.profile = PdoProfile::from_event_timer_ms(8).unwrap();
    cfg.mapping.kp_max = 850.;
    let mit_setup = build_compressed_mit_setup_sdo_writes(&cfg.mapping).unwrap();
    let limits = [(6, 1000), (2, 180), (1, 0)];
    for &id in bus.nodes {
        bus.plant
            .lock()
            .unwrap()
            .od
            .insert((id, 0x4572, 0), 425u16.to_le_bytes().to_vec());
    }
    let mut hw = ArmBus::new_with_arm_torque_limits(bus.clone(), cfg, &limits).unwrap();
    hw.initialize().await.unwrap();
    let p = bus.plant.lock().unwrap();
    let first_arm_start =
        p.tx.iter()
            .position(|f| f.id().raw() == 0 && f.data()[0] == 1 && (1..=6).contains(&f.data()[1]))
            .unwrap();
    for (slot, id) in (1..=6).rev().enumerate() {
        p.assert_shared_pdo_slot(id, slot as u8, 6, 10);
        // The batch finishes every arm node's configuration before starting the first arm node.
        assert!(p.tx[..first_arm_start].iter().any(
            |f| f.id().raw() == 0x600 + u32::from(id) && f.data()[..4] == [0x23, 0x16, 0x10, 1]
        ));
    }
    p.assert_shared_pdo_slot(15, 0, 1, 0x11);
    for &id in bus.nodes {
        assert_eq!(p.od[&(id, 0x1800, 5)], 8u16.to_le_bytes());
        for write in &mit_setup {
            assert_eq!(p.od[&(id, write.index, write.subindex)], write.data);
        }
        let configured = limits.iter().find(|(node, _)| *node == id);
        let expected = configured.map_or(425, |(_, limit)| *limit);
        assert_eq!(p.od[&(id, 0x4572, 0)], expected.to_le_bytes());
        let requests: Vec<_> = p
            .tx
            .iter()
            .filter(|f| f.id().raw() == 0x600 + u32::from(id) && f.data()[1..4] == [0x72, 0x45, 0])
            .map(|f| f.data()[0])
            .collect();
        if configured.is_some() {
            assert_eq!(requests, [0x2b, 0x40]);
        } else {
            assert!(requests.is_empty());
        }
    }
    assert_eq!(p.mode, [0; 7]);
    source.abort();
}

#[tokio::test]
async fn unconfirmed_arm_torque_limit_blocks_hold_until_initialization_succeeds() {
    let bus = Bus::new();
    let source = tokio::spawn(bus.clone().feedback());
    let mut hw = ArmBus::new_with_arm_torque_limits(bus.clone(), config(), &[(2, 125)]).unwrap();
    hw.initialize().await.unwrap();
    {
        let mut p = bus.plant.lock().unwrap();
        p.od.insert((2, 0x4572, 0), 800u16.to_le_bytes().to_vec());
        p.ignore_write_once = Some((2, 0x4572, 0));
    }
    let Err(hex_arm::Error::Batch(errors)) = hw.initialize().await else {
        panic!("expected the maximum torque read-back mismatch");
    };
    assert_eq!(errors.len(), 1);
    assert_eq!(errors[0].0, 2);
    assert!(hw.node_status(2).unwrap().lifecycle.is_ready());
    let before = bus.plant.lock().unwrap().tx.len();
    assert!(hw.enable_hold(common::arm(), axes()).await.is_err());
    bus.plant
        .lock()
        .unwrap()
        .assert_only_heartbeats_since(before);
    hw.initialize().await.unwrap();
    assert_eq!(
        bus.plant.lock().unwrap().od[&(2, 0x4572, 0)],
        125u16.to_le_bytes()
    );
    assert!(hw.enable_hold(common::arm(), axes()).await.is_ok());
    source.abort();
}

#[tokio::test]
async fn failed_preflight_invalidates_previous_arm_torque_limit_confirmation() {
    let bus = Bus::new();
    let source = tokio::spawn(bus.clone().feedback());
    let mut hw = ArmBus::new_with_arm_torque_limits(bus.clone(), config(), &[(2, 125)]).unwrap();
    hw.initialize().await.unwrap();
    // The tool rejects commissioning while the arm drives still report Disabled.
    bus.plant.lock().unwrap().mode[2] = 1;
    assert!(hw.initialize().await.is_err());
    let before = bus.plant.lock().unwrap().tx.len();
    assert!(hw.enable_hold(common::arm(), axes()).await.is_err());
    bus.plant
        .lock()
        .unwrap()
        .assert_only_heartbeats_since(before);
    source.abort();
}

#[tokio::test]
async fn arm_torque_limits_reject_invalid_node_ids_duplicates_and_excessive_values() {
    let bus = Bus::new();
    let mut cfg = config();
    cfg.arm_nodes.push(7);
    for limits in [
        &[(1, 1001)][..],
        &[(1, 100), (1, 200)],
        &[(0, 100)],
        &[(7, 100)],
        &[(3, 100)],
        &[(15, 100)],
    ] {
        assert!(ArmBus::new_with_arm_torque_limits(bus.clone(), cfg.clone(), limits).is_err());
    }
}

#[tokio::test]
async fn bare_arm_retries_only_the_failed_node_and_leaves_attached_auxiliary_alone() {
    let bus = Bus::new();
    bus.plant.lock().unwrap().abort_write_once = Some((2, 0x1016, 1));
    let source = tokio::spawn(bus.clone().feedback());
    let mut cfg = config();
    cfg.tool = None;
    let mut hw = ArmBus::new(bus.clone(), cfg).unwrap();
    let Err(hex_arm::Error::Batch(errors)) = hw.initialize().await else {
        panic!("expected the injected configuration failure");
    };
    assert_eq!(errors.iter().map(|e| e.0).collect::<Vec<_>>(), [2]);
    assert!(hw.node_status(1).unwrap().lifecycle.is_ready());
    let before = bus.plant.lock().unwrap().tx.len();
    hw.initialize().await.unwrap();
    let p = bus.plant.lock().unwrap();
    let nmt_targets: Vec<_> = p.tx[before..]
        .iter()
        .filter(|f| f.id().raw() == 0)
        .map(|f| f.data()[1])
        .collect();
    assert_eq!(nmt_targets, [2, 2]);
    assert!(p.tx.iter().any(|f| f.id().raw() == 0x70a));
    for id in [1, 2] {
        assert_eq!(p.od[&(id, 0x1016, 1)], [250, 0, 10, 0]);
    }
    p.assert_shared_pdo_slot(2, 1, 2, 10);
    assert!(
        p.tx.iter()
            .all(|f| f.id().raw() != 0x60f && !(f.id().raw() == 0 && f.data()[1] == 15))
    );
    assert_eq!(p.mode, [0; 3]);
    source.abort();
}

#[tokio::test]
async fn external_heartbeat_management_skips_broadcast_and_consumer_writes() {
    let bus = Bus::new();
    let source = tokio::spawn(bus.clone().feedback());
    let mut cfg = config();
    cfg.manage_heartbeat = false;
    let mut hw = ArmBus::new(bus.clone(), cfg).unwrap();
    hw.initialize().await.unwrap();
    let p = bus.plant.lock().unwrap();
    assert!(p.tx.iter().all(|f| f.id().raw() != 0x70a));
    for id in NODES {
        assert!(!p.od.contains_key(&(id, 0x1016, 1)));
    }
    source.abort();
}

fn axes() -> Vec<AxisControl> {
    ["shoulder", "elbow"]
        .into_iter()
        .enumerate()
        .map(|(i, name)| AxisControl {
            joint: name.into(),
            node_id: i as u8 + 1,
            direction: if i == 0 {
                Direction::Negative
            } else {
                Direction::Positive
            },
            zero_offset_rad: 0.,
            raw_nm_per_nm: if i == 0 { 2. } else { 1. },
            kp_nm_per_rad: 1.,
            kd_nm_s_per_rad: 0.1,
        })
        .collect()
}

#[tokio::test]
async fn trajectory_breakaway_reaches_the_wire_in_motor_units_and_respects_feedforward_limits() {
    use hex_arm::hardware::FrictionOptions;

    let bus = Bus::new();
    bus.plant.lock().unwrap().set_factory_calibration(1, true);
    let source = tokio::spawn(bus.clone().feedback());
    let mut cfg = config();
    cfg.profile = PdoProfile::from_event_timer_ms(20).unwrap();
    let map = cfg.mapping;
    let mut hw = ArmBus::new(bus.clone(), cfg).unwrap();
    hw.initialize().await.unwrap();
    let mut servo = hw
        .enable_hold_limited(common::arm(), axes(), &[0.4, 4.])
        .await
        .unwrap();
    servo.set_gravity_scale(&[0., 0.]).unwrap();
    servo
        .set_friction_options(
            1,
            FrictionOptions {
                scale: 1.,
                ramp_time: Duration::from_millis(1),
                max_assist_time: Duration::from_secs(1),
                ..Default::default()
            },
        )
        .unwrap();
    let before = bus.plant.lock().unwrap().tx.len();
    let period = Duration::from_millis(4);
    let limits = [AxisLimits {
        velocity: 1.,
        acceleration: 2.,
        jerk: 20.,
    }; 2];
    let check_torque = |expected_raw: [f32; 2]| {
        let p = bus.plant.lock().unwrap();
        let frame = p.tx.iter().rev().find(|f| f.id().raw() == 0x18a).unwrap();
        for (lane, torque) in frame.data().chunks_exact(8).zip(expected_raw) {
            let bytes = CompressedMitTarget {
                torque,
                ..CompressedMitTarget::ZERO
            }
            .to_le_bytes(&map);
            let torque_code = |b: &[u8]| u16::from_le_bytes([b[0], b[1]]) & 0xfff;
            assert_eq!(torque_code(lane), torque_code(&bytes));
        }
    };
    // Node 1 reverses the joint direction and uses two raw N·m per physical N·m.
    for (goal, expected_raw) in [(0.15, -0.75), (-0.15, 0.5)] {
        servo.move_joints(&[goal, 0.15], &limits).unwrap();
        let report = tokio::time::timeout(Duration::from_secs(1), async {
            loop {
                let report = servo.tick().await.unwrap();
                if servo.commanded_friction_nm()[0] == -expected_raw / 2. {
                    break report;
                }
                assert!(
                    !report.at_trajectory_end,
                    "missing breakaway assist toward {goal}"
                );
                tokio::time::sleep(period).await;
            }
        })
        .await
        .unwrap();
        assert_eq!(report.commanded_gravity_nm, [0., 0.]);
        assert_eq!(servo.commanded_friction_nm(), &[-expected_raw / 2., 0.]);
        assert_eq!(
            servo.commanded_feedforward_nm(),
            servo.commanded_friction_nm()
        );
        check_torque([expected_raw as f32, 0.]);

        if goal > 0. {
            servo.stop(&limits).unwrap();
            servo.tick().await.unwrap();
            assert_eq!(servo.commanded_friction_nm(), &[0., 0.]);
            check_torque([0., 0.]);
        } else {
            // Negative gravity leaves only 0.05 N·m of room for the negative assist.
            servo
                .set_gravity_scale(&[-0.35 / report.requested_gravity_nm[0], 0.])
                .unwrap();
            let saturated = servo.tick().await.unwrap();
            assert!((saturated.commanded_gravity_nm[0] + 0.35).abs() < 1e-10);
            assert!((servo.commanded_friction_nm()[0] + 0.05).abs() < 1e-10);
            assert_eq!(servo.commanded_feedforward_nm(), &[-0.4, 0.]);
            check_torque([0.8, 0.]);
        }
        servo
            .run_until(period, |r| r.at_trajectory_end)
            .await
            .unwrap();
        assert_eq!(servo.commanded_friction_nm(), &[0., 0.]);
        let held = servo.tick().await.unwrap();
        assert!(held.at_trajectory_end);
        assert_eq!(servo.commanded_friction_nm(), &[0., 0.]);
        check_torque([(-2. * held.commanded_gravity_nm[0]) as f32, 0.]);
    }
    assert!(
        bus.plant.lock().unwrap().tx[before..]
            .iter()
            .all(|f| matches!(f.id().raw(), 0x18a | 0x70a))
    );
    source.abort();
}

#[tokio::test]
async fn gravity_scales_reach_preload_and_live_frames_independently_of_pd_gains() {
    let bus = Bus::new();
    let source = tokio::spawn(bus.clone().feedback());
    let config = config();
    let map = config.mapping;
    let mut hw = ArmBus::new(bus.clone(), config).unwrap();
    hw.initialize().await.unwrap();
    let model = common::arm();
    let gravity = model.gravity_effort(&[0.; 2]).unwrap();
    let frame = |raw: [f64; 2]| {
        axes()
            .iter()
            .zip(raw)
            .flat_map(|(axis, torque)| {
                let gain_factor = axis.raw_nm_per_nm * std::f64::consts::TAU;
                CompressedMitTarget {
                    position: 0.,
                    velocity: 0.,
                    torque: torque as f32,
                    kp: (axis.kp_nm_per_rad * gain_factor) as f32,
                    kd: (axis.kd_nm_s_per_rad * gain_factor) as f32,
                }
                .to_le_bytes(&map)
            })
            .collect::<Vec<_>>()
    };
    let mut servo = hw
        .enable_hold_with_gravity_scale(model.clone(), axes(), &[0.25, 0.])
        .await
        .unwrap();
    let initial = servo.tick().await.unwrap();
    assert_eq!(initial.requested_gravity_nm, gravity);
    assert_eq!(initial.commanded_gravity_nm, [gravity[0] * 0.25, 0.]);

    servo.set_gravity_scale(&[0., 1.5]).unwrap();
    for invalid in [
        &[1.][..],
        &[1., -0.1],
        &[1., f64::NAN],
        &[f64::INFINITY, 1.],
    ] {
        assert!(servo.set_gravity_scale(invalid).is_err());
    }
    let updated = servo.tick().await.unwrap();
    assert_eq!(updated.commanded_gravity_nm, [0., gravity[1] * 1.5]);
    {
        let plant = bus.plant.lock().unwrap();
        let frames: Vec<_> = plant
            .tx
            .iter()
            .filter(|f| matches!(f.id().raw(), 0x18a | 0x28a))
            .collect();
        assert_eq!(
            frames.iter().map(|f| f.id().raw()).collect::<Vec<_>>(),
            [0x18a, 0x28a, 0x18a, 0x18a]
        );
        // The shoulder has negative direction and a raw torque factor of two.
        let preload = frame([-2. * gravity[0] * 0.25, 0.]);
        assert_eq!(frames[0].data(), preload);
        assert_eq!(frames[2].data(), preload);
        assert_eq!(frames[3].data(), frame([0., gravity[1] * 1.5]));
    }

    servo.set_gravity_scale(&[3., 1.]).unwrap();
    assert_eq!(servo.tick().await.unwrap().commanded_gravity_nm[0], -16.);
    drop(servo);
    let mut hold = hw.enable_hold(model, axes()).await.unwrap();
    assert_eq!(
        hold.tick().await.unwrap().commanded_gravity_nm,
        [-16., gravity[1]]
    );
    source.abort();
}

#[test]
fn cartesian_retarget_services_current_motion_and_uses_feedback_at_commit() {
    let runtime = tokio::runtime::Builder::new_current_thread()
        .enable_time()
        .max_blocking_threads(1)
        .build()
        .unwrap();
    runtime.block_on(async {
        let bus = Bus::new();
        let source = tokio::spawn(bus.clone().feedback());
        let mut hw = ArmBus::new(bus.clone(), config()).unwrap();
        hw.initialize().await.unwrap();
        let mut servo = hw.enable_hold(common::arm(), axes()).await.unwrap();
        let period = Duration::from_millis(4);
        let limits = [AxisLimits {
            velocity: 0.5,
            acceleration: 1.,
            jerk: 4.,
        }; 2];
        servo.move_joints(&[1., 0.2], &limits).unwrap();
        let target = CartesianTarget::Pose(servo.model().tcp_pose(&[-1., 0.4]).unwrap());
        assert!(
            servo
                .move_to(target, &limits, IkOptions::default(), Duration::ZERO)
                .await
                .is_err()
        );

        // Queue the IK job behind a gate so both build profiles exercise the waiting path.
        let (started, ready) = tokio::sync::oneshot::channel();
        let (release, gate) = std::sync::mpsc::channel::<()>();
        let worker = tokio::task::spawn_blocking(move || {
            started.send(()).unwrap();
            let _ = gate.recv();
        });
        ready.await.unwrap();
        let start = bus.plant.lock().unwrap().tx.len();
        let arm_frames = async {
            loop {
                let count = bus.plant.lock().unwrap().tx[start..]
                    .iter()
                    .filter(|f| f.id().raw() == 0x18a)
                    .count();
                if count >= 3 {
                    break;
                }
                tokio::time::sleep(period).await;
            }
        };
        tokio::select! {
            result = servo.move_to(target, &limits, IkOptions::default(), period) =>
                panic!("retarget completed while the planner was blocked: {result:?}"),
            result = tokio::time::timeout(Duration::from_secs(1), arm_frames) => result.unwrap(),
        }
        let old = servo.tick().await.unwrap();
        assert!(!old.at_trajectory_end && old.reference.position[0] > 0.);

        let drift = 0.1;
        let mut feedback = bus.rx.subscribe();
        let shift_and_release = async {
            bus.plant.lock().unwrap().rev[0] = drift;
            // Two matching position samples also let the velocity estimate return to zero.
            let expected = ((drift * 16777216.).round() as i32).to_le_bytes();
            for _ in 0..2 {
                loop {
                    let frame = feedback.recv().await.unwrap();
                    if frame.id().raw() == 0x181 && frame.data()[..4] == expected {
                        break;
                    }
                }
            }
            release.send(()).unwrap();
        };
        // Poll the retarget first to capture its seed before the encoder moves.
        let (moved, ()) = tokio::time::timeout(Duration::from_secs(2), async {
            tokio::join!(
                biased;
                servo.move_to(target, &limits, IkOptions::default(), period),
                shift_and_release,
            )
        })
        .await
        .unwrap();
        assert!(moved.unwrap() > 0.);
        let new = servo.tick().await.unwrap();
        assert!((new.reference.position[0] + drift * std::f64::consts::TAU).abs() < 0.005);
        let invalid_target = CartesianTarget::Position(Point3::new(f64::NAN, 0., 0.));
        assert!(
            servo
                .move_to(invalid_target, &limits, IkOptions::default(), period)
                .await
                .is_err()
        );
        assert!(!servo.tick().await.unwrap().at_trajectory_end);
        worker.await.unwrap();
        source.abort();
    });
}

#[tokio::test]
async fn batch_init_arm_servo_and_error_paths_preserve_drive_modes() {
    let bus = Bus::new();
    let source = tokio::spawn(bus.clone().feedback());
    let config = config();
    let map = config.mapping;
    let mut hw = ArmBus::new(bus.clone(), config).unwrap();
    hw.initialize().await.unwrap();
    {
        let p = bus.plant.lock().unwrap();
        assert_eq!(p.mode, [0; 3]);
        assert_eq!(p.od[&(15, 0x1016, 1)], [250, 0, 10, 0]);
        assert!(
            p.tx.iter()
                .all(|f| !matches!(f.id().raw(), 0x18a | 0x28a | 0x191 | 0x291))
        );
        assert!(
            p.tx.iter()
                .filter(|f| (0x601..=0x67f).contains(&f.id().raw())
                    && f.data()[1..4] == [1, 0x44, 0]
                    && f.data()[0] != 0x40)
                .all(|f| f.data()[4] == 0)
        );
    }
    // Retrying a completed batch rechecks the nodes and preserves their PDO maps.
    hw.initialize().await.unwrap();
    let mut model = common::arm();
    model
        .set_gravity(hex_arm::Vector3::new(0., 0., -10.))
        .unwrap();
    let mut servo = hw.enable_hold(model, axes()).await.unwrap();
    let report = servo.tick().await.unwrap();
    assert!((report.requested_gravity_nm[0] + 27.1).abs() < 1e-10);
    assert_eq!(report.commanded_gravity_nm[0], -16.);
    let expected = CompressedMitTarget {
        position: 0.,
        velocity: 0.,
        torque: 32.,
        kp: (2. * std::f64::consts::TAU) as f32,
        kd: (0.2 * std::f64::consts::TAU) as f32,
    }
    .to_le_bytes(&map);
    {
        let p = bus.plant.lock().unwrap();
        let pdos: Vec<_> =
            p.tx.iter()
                .filter(|f| matches!(f.id().raw(), 0x18a | 0x28a))
                .collect();
        assert_eq!(pdos[0].id().raw(), 0x18a);
        assert_eq!(pdos[1].id().raw(), 0x28a);
        assert_eq!(pdos[1].data(), &[4, 4]);
        assert_eq!(pdos.last().unwrap().data()[..8], expected);
        assert_eq!(p.mode, [4, 4, 0]);
    }
    // Change the encoder, not the hold target: gravity must follow the measured pose.
    bus.plant.lock().unwrap().rev[0] = -0.25;
    tokio::time::sleep(Duration::from_millis(20)).await;
    let report = servo.tick().await.unwrap();
    assert!(report.requested_gravity_nm.iter().all(|x| x.abs() < 1e-9));
    let limits = [AxisLimits {
        velocity: 0.5,
        acceleration: 1.,
        jerk: 4.,
    }; 2];
    assert!(
        servo
            .move_to(
                CartesianTarget::Position(Point3::new(90., 1., 6.)),
                &limits,
                IkOptions::default(),
                Duration::from_millis(4),
            )
            .await
            .is_err()
    );
    assert!(servo.tick().await.unwrap().at_trajectory_end);
    bus.plant.lock().unwrap().velocity[1] = 8.;
    tokio::time::sleep(Duration::from_millis(12)).await;
    assert!(servo.tick().await.is_ok());
    assert_eq!(bus.plant.lock().unwrap().mode, [4, 4, 0]);
    {
        let mut p = bus.plant.lock().unwrap();
        p.velocity[1] = 0.;
        p.rev[1] = 0.;
    }
    tokio::time::sleep(Duration::from_millis(20)).await;
    let goal = servo.model().tcp_pose(&[1.55, 0.02]).unwrap();
    let duration = servo
        .move_to(
            CartesianTarget::Pose(goal),
            &limits,
            IkOptions::default(),
            Duration::from_millis(4),
        )
        .await
        .unwrap();
    assert!(duration > 0.);
    assert!(!servo.tick().await.unwrap().at_trajectory_end);
    assert!(
        servo
            .run_until(Duration::from_millis(4), |r| r.at_trajectory_end)
            .await
            .unwrap()
            .at_trajectory_end
    );
    // Loss of telemetry only reports an error. Even dropping the servo sends no mode frame.
    source.abort();
    let _ = source.await;
    tokio::time::sleep(Duration::from_millis(230)).await;
    let tx = bus.plant.lock().unwrap().tx.len();
    assert!(servo.tick().await.is_err());
    drop(servo);
    let p = bus.plant.lock().unwrap();
    p.assert_only_heartbeats_since(tx);
    assert_eq!(p.mode, [4, 4, 0]);
}

#[tokio::test]
async fn hand_guiding_uses_fresh_joint_intent_zero_stiffness_and_directional_raw_torque() {
    use hex_arm::hardware::{FrictionOptions, HandGuidingSource};
    use std::{f64::consts::TAU, time::Instant};

    let bus = Bus::new();
    for id in [1, 2] {
        bus.plant.lock().unwrap().set_factory_calibration(id, true);
    }
    let source = tokio::spawn(bus.clone().feedback());
    let mut cfg = config();
    cfg.profile = PdoProfile::from_event_timer_ms(40).unwrap();
    let map = cfg.mapping;
    let mut hw = ArmBus::new(bus.clone(), cfg).unwrap();
    hw.initialize().await.unwrap();
    let mut servo = hw
        .enable_hand_guiding_with_gravity_scale(common::arm(), axes(), &[0.; 2])
        .await
        .unwrap();
    let options = FrictionOptions {
        scale: 1.,
        ramp_time: Duration::from_millis(1),
        position_deadband_rad: 0.0001,
        ..FrictionOptions::default()
    };
    for id in [1, 2] {
        servo.set_friction_options(id, options).unwrap();
    }
    let initial = servo.tick().await.unwrap();
    assert!(!initial.has_endpoint_feedback);
    assert_eq!(servo.commanded_friction_nm(), [0., 0.]);
    let limits = [AxisLimits {
        velocity: 0.5,
        acceleration: 1.,
        jerk: 4.,
    }; 2];
    assert!(servo.move_joints(&[0.2; 2], &limits).is_err());
    assert!(
        servo
            .set_external_joint_torques(Instant::now(), &[1.; 2])
            .is_err()
    );
    servo
        .set_hand_guiding_source(HandGuidingSource::ExternalTorque)
        .unwrap();
    assert!(
        servo
            .set_external_joint_torques(Instant::now(), &[1.])
            .is_err()
    );
    assert!(
        servo
            .set_external_joint_torques(Instant::now(), &[f64::NAN; 2])
            .is_err()
    );

    // Positive shoulder intent uses negative motor calibration. The elbow
    // is at its lower joint limit, so outward assistance must remain zero.
    let wire = |torque: f32, factor: f64| {
        CompressedMitTarget {
            torque,
            kd: (0.1 * factor * TAU) as f32,
            ..CompressedMitTarget::ZERO
        }
        .to_le_bytes(&map)
    };
    tokio::time::timeout(Duration::from_secs(1), async {
        loop {
            servo
                .set_external_joint_torques(Instant::now(), &[1., -1.])
                .unwrap();
            let report = servo.tick().await.unwrap();
            assert_eq!(report.commanded_gravity_nm, [0.; 2]);
            assert_eq!(servo.commanded_friction_nm()[1], 0.);
            if servo.commanded_friction_nm()[0] == 0.375 {
                assert_eq!(servo.commanded_feedforward_nm(), [0.375, 0.]);
                let p = bus.plant.lock().unwrap();
                let last = p.tx.iter().rfind(|f| f.id().raw() == 0x18a).unwrap();
                assert_eq!(last.data()[..8], wire(-0.75, 2.));
                assert_eq!(last.data()[8..], wire(0., 1.));
                break;
            }
            tokio::time::sleep(Duration::from_millis(4)).await;
        }
    })
    .await
    .unwrap();
    // The input expires while the encoders and servo loop are still healthy.
    tokio::time::sleep(options.external_torque_max_age + Duration::from_millis(2)).await;
    servo.tick().await.unwrap();
    assert_eq!(servo.commanded_friction_nm(), [0., 0.]);

    servo
        .set_hand_guiding_source(HandGuidingSource::EncoderMotion)
        .unwrap();
    servo.tick().await.unwrap();
    bus.plant.lock().unwrap().velocity[0] = 0.03 / TAU;
    tokio::time::timeout(Duration::from_secs(1), async {
        loop {
            tokio::time::sleep(Duration::from_millis(4)).await;
            servo.tick().await.unwrap();
            if servo.commanded_friction_nm()[0] < 0. {
                break;
            }
        }
    })
    .await
    .unwrap();
    bus.plant.lock().unwrap().velocity[0] = 0.;
    servo
        .run_until(Duration::from_millis(4), |r| {
            r.measured_velocity_rad_s[0] == Some(0.)
        })
        .await
        .unwrap();
    assert_eq!(servo.commanded_friction_nm(), [0., 0.]);
    source.abort();
}

fn six_axis_description() -> hex_arm::Description {
    let mut xml = String::from(r#"<robot name="firefly_y6"><link name="base_link"/>"#);
    let mut parent = String::from("base_link");
    for i in 1..=6 {
        let velocity = if i == 1 { 0.5 } else { 6.0 };
        let (lower, upper) = if i == 2 { (-1.57, 2.09) } else { (-3., 3.) };
        xml.push_str(&format!(
            r#"
            <link name="link_{i}"><inertial><origin xyz="1 0 0"/><mass value="1"/>
              <inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
            <joint name="joint_{i}" type="revolute"><parent link="{parent}"/>
              <child link="link_{i}"/><axis xyz="0 1 0"/>
              <limit lower="{lower}" upper="{upper}" velocity="{velocity}" effort="6"/></joint>"#
        ));
        parent = format!("link_{i}");
    }
    xml.push_str("</robot>");
    hex_arm::Description::from_urdf(&xml, "base_link", "link_6").unwrap()
}

#[tokio::test]
async fn parked_firefly_starts_and_moves_inward_with_encoder_drift() {
    use hex_arm::LinearOptions;
    use hex_arm::hardware::{GoalTolerance, firefly_y6_bare as bare};
    use std::f64::consts::TAU;

    const PARKED: f64 = -1.5729;
    let bus = Bus::with_nodes(&[1, 2, 3, 4, 5, 6]);
    bus.plant.lock().unwrap().rev[1] = 0.25;
    let source = tokio::spawn(bus.clone().feedback());
    let config = BusConfig::firefly_y6(None);
    let map = config.mapping;
    let mut hw = ArmBus::new(bus.clone(), config).unwrap();
    hw.initialize().await.unwrap();
    let mut calibration = [bare::AxisCalibration {
        direction: Direction::Positive,
        zero_offset_rad: 0.,
        raw_nm_per_nm: 1.,
    }; 6];
    calibration[1].direction = Direction::Negative;
    calibration[1].zero_offset_rad = PARKED + TAU / 4.;

    let before = bus.plant.lock().unwrap().tx.len();
    let mut outside = calibration;
    outside[1].zero_offset_rad -= 0.001;
    assert!(
        bare::enable_hold(&mut hw, six_axis_description(), outside)
            .await
            .is_err()
    );
    bus.plant
        .lock()
        .unwrap()
        .assert_only_heartbeats_since(before);

    let mut servo = bare::enable_hold(&mut hw, six_axis_description(), calibration)
        .await
        .unwrap();
    let period = Duration::from_millis(4);
    let timeout = Duration::from_secs(2);
    let tolerance = GoalTolerance::default();
    let boundary = [0., -1.57, 0., 0., 0., 0.];
    {
        let plant = bus.plant.lock().unwrap();
        let preload = plant.tx[before..]
            .iter()
            .find(|f| f.id().raw() == 0x18a)
            .unwrap();
        let expected = CompressedMitTarget {
            position: ((calibration[1].zero_offset_rad - boundary[1]) / TAU) as f32,
            ..CompressedMitTarget::ZERO
        }
        .to_le_bytes(&map);
        // Position occupies the last two bytes of each eight-byte joint lane.
        assert_eq!(preload.data()[14..16], expected[6..8]);
    }
    let gravity = servo.model().gravity_effort(&boundary).unwrap();
    let held = servo
        .run_until_settled(period, timeout, tolerance)
        .await
        .unwrap();
    assert_eq!(held.measured_q[1], PARKED);
    assert_eq!(held.reference.position, boundary);
    assert_eq!(held.requested_gravity_nm, gravity);
    assert!(!held.at_goal(GoalTolerance {
        position_rad: 0.0001,
        ..tolerance
    }));

    let limits = bare::planning_limits([4.; 6]);
    assert!(servo.move_joints(&held.measured_q, &limits).is_err());
    servo.stop(&limits).unwrap();
    assert!(servo.tick().await.unwrap().at_trajectory_end);
    // A stationary line must pass the TCP recheck even with a tolerance tighter than the drift.
    servo
        .run_until_settled(period, timeout, tolerance)
        .await
        .unwrap();
    let tcp = servo.model().tcp_pose(&boundary).unwrap();
    let line = LinearOptions {
        orientation_tolerance_rad: 0.0002,
        ..Default::default()
    };
    servo
        .move_linear(tcp, &limits, IkOptions::default(), line, period)
        .await
        .unwrap();

    let goal = [0., -1.5, 0., 0., 0., 0.];
    assert!(servo.move_joints(&goal, &limits).unwrap() > 0.);
    bus.plant.lock().unwrap().track_arm = true;
    let reached = servo
        .run_until_settled(period, timeout, tolerance)
        .await
        .unwrap();
    assert!((reached.measured_q[1] - goal[1]).abs() <= tolerance.position_rad);

    {
        let mut plant = bus.plant.lock().unwrap();
        plant.track_arm = false;
        plant.rev[1] = 0.251;
    }
    tokio::time::sleep(Duration::from_millis(20)).await;
    let before = bus.plant.lock().unwrap().tx.len();
    assert!(servo.tick().await.is_err());
    assert!(servo.move_joints(&goal, &limits).is_err());
    bus.plant
        .lock()
        .unwrap()
        .assert_only_heartbeats_since(before);
    source.abort();
}

#[tokio::test]
async fn bare_firefly_deployment_parameters_reach_the_preload_and_hold_frames() {
    use hex_arm::hardware::firefly_y6_bare as bare;
    use std::f64::consts::TAU;

    let jerks = [2., 3., 4., 5., 6., 7.];
    for (i, limit) in bare::planning_limits(jerks).iter().enumerate() {
        assert_eq!(limit.velocity, 2.0106192982974673);
        assert_eq!(limit.acceleration, 0.9375);
        assert_eq!(limit.jerk, jerks[i]);
    }
    let factors = [1.5, 0.5, 1., 1., 1., 1.];
    let calibration = std::array::from_fn(|i| bare::AxisCalibration {
        direction: if i < 2 {
            Direction::Negative
        } else {
            Direction::Positive
        },
        zero_offset_rad: if i == 0 { TAU / 16. } else { 0. },
        raw_nm_per_nm: factors[i],
    });
    for (min, max) in [(-32., 32.), (-1.5, 2.)] {
        let bus = Bus::with_nodes(&[1, 2, 3, 4, 5, 6]);
        bus.plant.lock().unwrap().rev[0] = 1. / 16.;
        let source = tokio::spawn(bus.clone().feedback());
        let mut config = BusConfig::firefly_y6(None);
        config.mapping.torque_min = min;
        config.mapping.torque_max = max;
        let map = config.mapping;
        let mut hw = ArmBus::new(bus.clone(), config).unwrap();
        hw.initialize().await.unwrap();
        let mut servo = bare::enable_hold(&mut hw, six_axis_description(), calibration)
            .await
            .unwrap();
        let joints = servo.model().joints();
        assert_eq!(joints[0].velocity, 0.5);
        assert_eq!(joints[1].velocity, 2.2340214425527414);
        assert_eq!(joints[1].acceleration, 1.2566370614359172);
        let report = servo.tick().await.unwrap();
        let kp = [100., 100., 150., 110., 80., 80.];
        let raw_torques = [0.3_f64, 2.5, -5., -1., -0.2, -0.1];
        let mut expected = Vec::new();
        for i in 0..6 {
            assert!(report.measured_q[i].abs() < 1e-12);
            // hex-arm-dynamics accumulates the six masses in f32.
            assert!((report.requested_gravity_nm[i] + (6 - i) as f64 * 9.81).abs() < 1e-5);
            let raw = raw_torques[i].clamp(min.into(), max.into());
            let sign = if i < 2 { -1. } else { 1. };
            assert!((report.commanded_gravity_nm[i] - sign * raw / factors[i]).abs() < 1e-10);
            expected.extend_from_slice(
                &CompressedMitTarget {
                    position: if i == 0 { 1. / 16. } else { 0. },
                    velocity: 0.,
                    kp: (kp[i] * factors[i] * TAU) as f32,
                    kd: (15. * factors[i] * TAU) as f32,
                    torque: raw as f32,
                }
                .to_le_bytes(&map),
            );
        }
        {
            let p = bus.plant.lock().unwrap();
            let mut frames =
                p.tx.iter()
                    .filter(|f| matches!(f.id().raw(), 0x18a | 0x28a));
            assert_eq!(frames.next().unwrap().data(), expected.as_slice());
            assert_eq!(frames.next().unwrap().data(), &[4; 6]);
            assert_eq!(frames.next().unwrap().data(), expected.as_slice());
            assert!(frames.next().is_none());
        }
        bus.plant.lock().unwrap().velocity[1] = 1.; // 2π rad/s, above the planning limit
        tokio::time::sleep(Duration::from_millis(20)).await;
        assert!(servo.tick().await.is_ok());
        assert_eq!(bus.plant.lock().unwrap().mode, [4; 6]);
        source.abort();
    }
}

#[tokio::test]
async fn calibrated_tool_feedback_updates_tcp_and_gravity_without_enabling_the_tool() {
    use hex_arm::{Description, Isometry3, ToolModel, hardware::ToolEncoder};
    let xml = r#"<robot name="slide"><link name="root"/><link name="finger"><inertial><mass value="1"/>
      <inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
      <joint name="q" type="prismatic"><parent link="root"/><child link="finger"/><axis xyz="1 0 0"/>
      <limit lower="0" upper="0.04" velocity="0.1" effort="20"/></joint></robot>"#;
    let mut cfg = config();
    cfg.tool.as_mut().unwrap().encoder = Some(ToolEncoder {
        joint_index: 0,
        units_per_rev: 0.04,
        offset: 0.,
    });
    let bus = Bus::new();
    let source = tokio::spawn(bus.clone().feedback());
    let mut hw = ArmBus::new(bus.clone(), cfg).unwrap();
    hw.initialize().await.unwrap();
    let mut arm = common::arm();
    arm.set_tool(Some(
        ToolModel::new(
            Description::from_urdf(xml, "root", "finger").unwrap(),
            Isometry3::identity(),
            &[0.],
        )
        .unwrap(),
    ));
    let mut servo = hw.enable_hold(arm, axes()).await.unwrap();
    let initial = servo.tick().await.unwrap();
    bus.plant.lock().unwrap().rev[2] = 0.5;
    tokio::time::sleep(Duration::from_millis(20)).await;
    let next = servo.tick().await.unwrap();
    assert!((servo.model().tool().unwrap().positions()[0] - 0.02).abs() < 1e-10);
    assert!(
        (next.requested_gravity_nm[0] - initial.requested_gravity_nm[0] + 0.02 * 9.80665).abs()
            < 1e-10
    );
    assert_eq!(bus.plant.lock().unwrap().mode[2], 0);
    source.abort();
}

#[tokio::test]
async fn commissioning_an_enabled_node_is_read_only_for_the_whole_batch() {
    let bus = Bus::new();
    bus.plant.lock().unwrap().mode[1] = 4;
    let source = tokio::spawn(bus.clone().feedback());
    let mut hw = ArmBus::new(bus.clone(), config()).unwrap();
    assert!(hw.initialize().await.is_err());
    let p = bus.plant.lock().unwrap();
    assert_eq!(p.mode, [0, 4, 0]);
    assert!(
        p.tx.iter()
            .filter(|f| f.id().raw() != 0x70a)
            .all(|f| (0x601..=0x67f).contains(&f.id().raw()) && f.data()[0] == 0x40)
    );
    source.abort();
}

fn gp80_fixture() -> (BusConfig, hex_arm::ToolModel) {
    use hex_arm::{Description, Isometry3, ToolModel, hardware::ToolEncoder};
    let xml = r#"<robot name="gp80"><link name="root"/><link name="finger"/>
      <joint name="finger_joint1" type="prismatic"><parent link="root"/><child link="finger"/>
      <axis xyz="1 0 0"/><limit lower="0" upper="0.03825" velocity="0.021" effort="20"/></joint></robot>"#;
    let mut cfg = config();
    cfg.tool.as_mut().unwrap().encoder = Some(ToolEncoder {
        joint_index: 0,
        units_per_rev: -0.05,
        offset: 0.01,
    });
    let gripper = ToolModel::new(
        Description::from_urdf(xml, "root", "finger").unwrap(),
        Isometry3::identity(),
        &[0.],
    )
    .unwrap();
    (cfg, gripper)
}

#[tokio::test]
async fn gripper_rejects_excessive_torque_before_sending_commands() {
    use hex_arm::hardware::{GripperLimits, GripperTarget};
    let bus = Bus::new();
    let (cfg, gripper) = gp80_fixture();
    let source = tokio::spawn(bus.clone().feedback());
    let mut hw = ArmBus::new(bus.clone(), cfg).unwrap();
    hw.initialize().await.unwrap();
    let mut arm = common::arm();
    arm.set_tool(Some(gripper));
    let mut servo = hw.enable_hold(arm, axes()).await.unwrap();

    let before = bus.plant.lock().unwrap().tx.len();
    let limits = GripperLimits {
        width_speed_m_s: 0.1,
        width_acceleration_m_s2: 0.2,
        max_torque_permille: 1001,
    };
    let error = servo
        .command_gripper(GripperTarget::Open, limits, Duration::from_millis(4))
        .await
        .unwrap_err();
    assert!(matches!(error, hex_arm::Error::Invalid(reason) if reason.contains("1001")));
    bus.plant
        .lock()
        .unwrap()
        .assert_only_heartbeats_since(before);
    source.abort();
}

#[tokio::test]
async fn gp80_commands_use_independent_position_drive_and_measured_arrival() {
    use hex_arm::hardware::{GripperLimits, GripperTarget};
    let period = Duration::from_millis(4);
    let bus = Bus::new();
    let (cfg, gripper) = gp80_fixture();
    let source = tokio::spawn(bus.clone().feedback());
    let mut hw = ArmBus::new(bus.clone(), cfg).unwrap();
    hw.initialize().await.unwrap();
    let mut servo = hw.enable_hold(common::arm(), axes()).await.unwrap();
    let limits = GripperLimits {
        width_speed_m_s: 0.1,
        width_acceleration_m_s2: 0.2,
        max_torque_permille: 120,
    };
    assert!(
        servo
            .command_gripper(GripperTarget::Open, limits, period)
            .await
            .is_err()
    );
    servo.set_tool(Some(gripper)).unwrap();
    assert!((servo.gripper_state().unwrap().width_m - 0.02).abs() < 1e-9);
    let before = bus.plant.lock().unwrap().tx.len();
    assert!(
        servo
            .command_gripper(GripperTarget::Width(0.08), limits, period)
            .await
            .is_err()
    );
    bus.plant
        .lock()
        .unwrap()
        .assert_only_heartbeats_since(before);
    bus.plant.lock().unwrap().abort_write_once = Some((15, 0x4581, 0));
    assert!(
        servo
            .command_gripper(GripperTarget::Open, limits, period)
            .await
            .is_err()
    );
    {
        let plant = bus.plant.lock().unwrap();
        assert_eq!(plant.mode, [4, 4, 0]);
        assert!(!plant.od.contains_key(&(15, 0x457a, 0)));
    }
    let open = servo
        .command_gripper(GripperTarget::Open, limits, period)
        .await
        .unwrap();
    assert!((open - 0.0765).abs() < 1e-12);
    {
        let p = bus.plant.lock().unwrap();
        assert_eq!(p.mode, [4, 4, 1]);
        assert_eq!(p.od[&(15, 0x4572, 0)], 120u16.to_le_bytes());
        let velocity = f32::from_le_bytes(p.od[&(15, 0x4581, 0)][..].try_into().unwrap());
        assert!((velocity - 0.021 / 0.05).abs() < 1e-6);
        let raw = i32::from_le_bytes(p.od[&(15, 0x457a, 0)][..].try_into().unwrap());
        assert_eq!(
            raw,
            ((0.03825_f64 - 0.01) / -0.05 * 16777216.).round() as i32
        );
        assert!(p.tx[before..].iter().any(|f| f.id().raw() == 0x18a));
    }
    // The drive accepted its command, but the stationary jaws have not arrived.
    assert!(matches!(
        servo
            .wait_gripper(open, 0.0001, 0.002, period, Duration::from_millis(30))
            .await,
        Err(hex_arm::Error::GripperTimeout { .. })
    ));
    assert!(servo.set_tool(None).is_err());
    bus.plant.lock().unwrap().track_gripper = true;
    servo
        .wait_gripper(open, 0.0001, 0.002, period, Duration::from_secs(2))
        .await
        .unwrap();
    for target in [GripperTarget::Width(0.03), GripperTarget::Closed] {
        let width = servo.command_gripper(target, limits, period).await.unwrap();
        let state = servo
            .wait_gripper(width, 0.0001, 0.002, period, Duration::from_secs(2))
            .await
            .unwrap();
        assert!((state.width_m - width).abs() < 0.0001);
        assert!((2.0 * servo.model().tool().unwrap().positions()[0] - width).abs() < 0.0001);
    }
    servo.disable_gripper(period).await.unwrap();
    servo.set_tool(None).unwrap();
    assert!(servo.gripper_state().is_err());
    assert!(servo.tick().await.unwrap().at_trajectory_end);
    drop(servo);
    hw.disable_tool().await.unwrap();
    assert_eq!(bus.plant.lock().unwrap().mode, [4, 4, 0]);
    source.abort();
}

#[tokio::test]
async fn gr80_controls_the_rotary_jaw_in_radians() {
    check_gr80_commands(-0.266, 0.0, -0.266).await;
    check_gr80_commands(0.0, 0.6, 0.6).await;
}

async fn check_gr80_commands(lower: f64, upper: f64, expected_open: f64) {
    use hex_arm::hardware::{Gr80Limits, Gr80Target, GripperLimits, GripperTarget, ToolEncoder};
    use hex_arm::{Description, Error, Isometry3, ToolModel};
    let xml = format!(
        r#"<robot name="gr80"><link name="root"/><link name="jaw"/>
      <joint name="jaw_joint1" type="revolute"><parent link="root"/><child link="jaw"/>
      <axis xyz="0 1 0"/><limit lower="{lower}" upper="{upper}" velocity="3" effort="10"/></joint></robot>"#
    );
    let tool = |xml: &str| {
        ToolModel::new(
            Description::from_urdf(xml, "root", "jaw").unwrap(),
            Isometry3::identity(),
            &[0.0],
        )
        .unwrap()
    };
    let period = Duration::from_millis(4);
    let bus = Bus::new();
    let mut cfg = config();
    let offset = expected_open / 3.0;
    cfg.tool.as_mut().unwrap().encoder = Some(ToolEncoder {
        joint_index: 0,
        units_per_rev: -2.0,
        offset,
    });
    let source = tokio::spawn(bus.clone().feedback());
    let mut hw = ArmBus::new(bus.clone(), cfg).unwrap();
    hw.initialize().await.unwrap();
    let mut arm = common::arm();
    arm.set_tool(Some(tool(&xml)));
    let mut servo = hw.enable_hold(arm, axes()).await.unwrap();
    assert_eq!(servo.model().tool().unwrap().positions(), &[offset]);
    assert_eq!(servo.gr80_state().unwrap().angle_rad, offset);
    assert!(servo.gripper_state().is_err());
    assert!(
        servo
            .set_tool(Some(tool(&xml.replace("revolute", "prismatic"))))
            .is_err()
    );
    assert!(
        servo
            .set_tool(Some(tool(&xml.replace("jaw_joint1", "gear_joint"))))
            .is_err()
    );
    bus.plant.lock().unwrap().velocity[2] = 0.125;
    tokio::time::sleep(Duration::from_millis(25)).await;
    assert!((servo.gr80_state().unwrap().velocity_rad_s.unwrap() + 0.25).abs() < 1e-4);
    bus.plant.lock().unwrap().velocity[2] = 0.;

    let limits = Gr80Limits {
        speed_rad_s: 4.,
        acceleration_rad_s2: 2.,
        max_torque_permille: 120,
    };
    let before = bus.plant.lock().unwrap().tx.len();
    let gp80_limits = GripperLimits {
        width_speed_m_s: 0.01,
        width_acceleration_m_s2: 0.02,
        max_torque_permille: 120,
    };
    assert!(
        servo
            .command_gripper(GripperTarget::Width(0.03), gp80_limits, period)
            .await
            .is_err()
    );
    for angle in [lower - 0.01, upper + 0.01, f64::NAN] {
        assert!(
            servo
                .command_gr80(Gr80Target::Angle(angle), limits, period)
                .await
                .is_err()
        );
    }
    bus.plant
        .lock()
        .unwrap()
        .assert_only_heartbeats_since(before);
    let open = servo
        .command_gr80(Gr80Target::Open, limits, period)
        .await
        .unwrap();
    assert_eq!(open, expected_open);
    {
        let plant = bus.plant.lock().unwrap();
        assert_eq!(plant.mode, [4, 4, 1]);
        assert_eq!(plant.od[&(15, 0x4572, 0)], 120u16.to_le_bytes());
        assert_eq!(plant.od[&(15, 0x4581, 0)], 1.5f32.to_le_bytes()); // 3 rad/s / 2 rad/rev
        assert_eq!(plant.od[&(15, 0x4583, 0)], 1f32.to_le_bytes());
        assert_eq!(plant.od[&(15, 0x4584, 0)], 1f32.to_le_bytes());
        let raw = ((open - offset) / -2.0 * 16777216.).round() as i32;
        assert_eq!(plant.od[&(15, 0x457a, 0)], raw.to_le_bytes());
    }
    assert!(matches!(
        servo.wait_gr80(open, 1e-5, 1e-3, period, Duration::from_millis(30)).await,
        Err(Error::Gr80Timeout { angle_rad, .. }) if angle_rad == open
    ));
    assert!(servo.set_tool(None).is_err());
    bus.plant.lock().unwrap().track_gripper = true;
    for (target, expected) in [
        (Gr80Target::Open, expected_open),
        (Gr80Target::Angle(offset), offset),
        (Gr80Target::Closed, 0.),
    ] {
        let angle = servo.command_gr80(target, limits, period).await.unwrap();
        assert_eq!(angle, expected);
        let state = servo
            .wait_gr80(angle, 1e-5, 1e-3, period, Duration::from_secs(2))
            .await
            .unwrap();
        assert!((state.angle_rad - angle).abs() < 1e-5);
        assert!((servo.model().tool().unwrap().positions()[0] - angle).abs() < 1e-5);
    }
    servo.disable_gripper(period).await.unwrap();
    bus.plant.lock().unwrap().rev[2] = 1.;
    tokio::time::sleep(Duration::from_millis(20)).await;
    assert!(matches!(
        servo.gr80_state(),
        Err(Error::Node { node: 15, .. })
    ));
    assert!(matches!(
        servo.tick().await,
        Err(Error::Node { node: 15, .. })
    ));
    servo.set_tool(None).unwrap();
    assert!(servo.tick().await.is_ok());
    assert_eq!(bus.plant.lock().unwrap().mode, [4, 4, 0]);
    source.abort();
}

#[tokio::test]
async fn arrival_requires_new_position_feedback_from_every_axis_after_the_endpoint() {
    use hex_arm::hardware::GoalTolerance;
    let bus = Bus::new();
    let mut cfg = config();
    cfg.tool = None;
    let source = tokio::spawn(bus.clone().feedback());
    let mut hw = ArmBus::new(bus.clone(), cfg).unwrap();
    hw.initialize().await.unwrap();
    let mut servo = hw.enable_hold(common::arm(), axes()).await.unwrap();
    let period = Duration::from_millis(4);
    let timeout = Duration::from_secs(1);
    let tolerance = GoalTolerance::default();
    servo
        .run_until_settled(period, timeout, tolerance)
        .await
        .unwrap();

    // A stationary stop has the same endpoint as the previous hold. Its last
    // in-tolerance samples cannot confirm the new command.
    let limits = [AxisLimits {
        velocity: 0.5,
        acceleration: 1.,
        jerk: 4.,
    }; 2];
    servo.stop(&limits).unwrap();
    {
        let mut plant = bus.plant.lock().unwrap();
        plant.suppress_position_for = Some(1);
        plant.rev[0] = 0.1;
    }
    let first = servo.tick().await.unwrap();
    assert!(first.at_trajectory_end);
    assert!(!first.has_endpoint_feedback);
    assert!(!first.at_goal(tolerance));
    // Other nodes continue publishing during the wait. The frozen axis first
    // prevents arrival through the endpoint fence, then triggers a stale error.
    assert!(matches!(
        servo
            .run_until_settled(period, Duration::from_millis(80), tolerance)
            .await,
        Err(hex_arm::Error::Node { node: 1, .. })
    ));
    assert_eq!(&bus.plant.lock().unwrap().mode[..2], &[4, 4]);

    bus.plant.lock().unwrap().suppress_position_for = None;
    // Give the bus time to publish and rebuild its velocity estimate after the gap.
    tokio::time::sleep(Duration::from_millis(25)).await;
    let displaced = servo.tick().await.unwrap();
    assert!(displaced.has_endpoint_feedback);
    assert!((displaced.measured_q[0] + 0.1 * std::f64::consts::TAU).abs() < 1e-5);
    assert!(!displaced.at_goal(tolerance));
    bus.plant.lock().unwrap().rev[0] = 0.;
    let settled = servo
        .run_until_settled(period, timeout, tolerance)
        .await
        .unwrap();
    assert!(settled.at_goal(tolerance));
    source.abort();
}

#[tokio::test]
async fn joint_motion_confirms_tracking_and_supports_settling_timeout() {
    use hex_arm::hardware::GoalTolerance;
    let bus = Bus::new();
    let mut cfg = config();
    cfg.tool = None;
    let source = tokio::spawn(bus.clone().feedback());
    let mut hw = ArmBus::new(bus.clone(), cfg).unwrap();
    hw.initialize().await.unwrap();
    let mut servo = hw.enable_hold(common::arm(), axes()).await.unwrap();
    let limits = [AxisLimits {
        velocity: 0.5,
        acceleration: 1.,
        jerk: 4.,
    }; 2];
    let period = Duration::from_millis(4);
    let tolerance = GoalTolerance::default();
    servo.move_joints(&[-0.02, 0.03], &limits).unwrap();
    let ended = servo
        .run_until(period, |r| r.at_trajectory_end)
        .await
        .unwrap();
    assert!(!ended.at_goal(tolerance));
    assert!(matches!(
        servo
            .run_until_settled(period, Duration::from_millis(30), tolerance)
            .await,
        Err(hex_arm::Error::MotionTimeout(_))
    ));
    bus.plant.lock().unwrap().track_arm = true;
    assert!(
        servo
            .run_until_settled(period, Duration::from_secs(1), tolerance)
            .await
            .unwrap()
            .at_goal(tolerance)
    );

    let goal = [-0.32, 0.24];
    servo.move_joints(&goal, &limits).unwrap();
    servo
        .run_until(period, |report| report.reference.velocity[0].abs() > 0.08)
        .await
        .unwrap();
    servo.stop(&limits).unwrap();
    let stopped = servo
        .run_until_settled(period, Duration::from_secs(2), tolerance)
        .await
        .unwrap();
    assert!(stopped.at_goal(tolerance));
    assert!((stopped.measured_q[0] - goal[0]).abs() > 0.1);
    source.abort();
}

#[tokio::test]
#[ignore = "requires HEX_ARM_PRODUCTS with Firefly Y6 and GP80 product descriptions"]
async fn loaded_firefly_executes_a_tcp_line_over_can() {
    use hex_arm::hardware::{GoalTolerance, ToolEncoder};
    use hex_arm::{ArmModel, Description, Isometry3, LinearOptions, ToolModel};
    let products = std::path::PathBuf::from(std::env::var_os("HEX_ARM_PRODUCTS").unwrap());
    let mut model =
        ArmModel::new(Description::from_product_dir(products.join("firefly_y6")).unwrap()).unwrap();
    let q = firefly::configuration(&model);
    let bus = Bus::with_nodes(&[1, 2, 3, 4, 5, 6, 15]);
    {
        let mut p = bus.plant.lock().unwrap();
        for (i, x) in q.iter().enumerate() {
            p.rev[i] = x / std::f64::consts::TAU;
        }
        p.track_arm = true;
    }
    let source = tokio::spawn(bus.clone().feedback());
    let mut cfg = BusConfig::firefly_y6(Some(15));
    cfg.tool.as_mut().unwrap().encoder = Some(ToolEncoder {
        joint_index: 0,
        units_per_rev: 0.04,
        offset: 0.,
    });
    let mut hw = ArmBus::new(bus, cfg).unwrap();
    hw.initialize().await.unwrap();
    model.set_tool(Some(
        ToolModel::gp80(products.join("gp80"), Isometry3::identity(), 0.).unwrap(),
    ));
    let axes: Vec<_> = model
        .joints()
        .iter()
        .enumerate()
        .map(|(i, j)| AxisControl {
            joint: j.name.clone(),
            node_id: i as u8 + 1,
            direction: Direction::Positive,
            zero_offset_rad: 0.,
            raw_nm_per_nm: 1.,
            kp_nm_per_rad: 1.,
            kd_nm_s_per_rad: 0.1,
        })
        .collect();
    assert!(
        hw.enable_hold_limited(model.clone(), axes.clone(), &[1.0; 5])
            .await
            .is_err()
    );
    let mut servo = hw
        .enable_hold_limited(model, axes, &[0.3; 6])
        .await
        .unwrap();
    let period = Duration::from_millis(4);
    let tolerance = GoalTolerance::default();
    let initial = servo
        .run_until_settled(period, Duration::from_secs(1), tolerance)
        .await
        .unwrap();
    assert!(
        initial
            .requested_gravity_nm
            .iter()
            .any(|tau| tau.abs() > 0.3)
    );
    assert!(
        initial
            .commanded_gravity_nm
            .iter()
            .all(|tau| tau.abs() <= 0.3)
    );
    let mut target = servo.model().tcp_pose(&initial.measured_q).unwrap();
    target.translation.x += 0.012;
    let limits = [AxisLimits {
        velocity: 0.5,
        acceleration: 1.,
        jerk: 4.,
    }; 6];
    servo
        .move_linear(
            target,
            &limits,
            IkOptions::default(),
            LinearOptions::default(),
            period,
        )
        .await
        .unwrap();
    let done = servo
        .run_until_settled(period, Duration::from_secs(6), tolerance)
        .await
        .unwrap();
    let tcp = servo.model().tcp_pose(&done.measured_q).unwrap();
    assert!((tcp.translation.vector - target.translation.vector).norm() < 0.001);
    assert!(tcp.rotation.angle_to(&target.rotation) < 0.01);
    source.abort();
}

#[tokio::test]
async fn gripper_retargets_under_the_lower_ceiling_across_cancellation_and_retry() {
    use GripperTarget::{Closed, Open};
    use hex_arm::hardware::{GripperLimits, GripperTarget, Servo};

    // Apply the selected SDO but withhold its reply. Drop the command after
    // seeing a subsequent main-arm PDO while the operation is still pending.
    async fn cancel_at(
        servo: &mut Servo<'_>,
        bus: &Bus,
        target: GripperTarget,
        limits: GripperLimits,
        index: u16,
        upload: bool,
    ) {
        let (seen, received) = tokio::sync::oneshot::channel();
        bus.plant.lock().unwrap().suppress_tool_reply = Some((index, upload, seen));
        let period = Duration::from_millis(4);
        tokio::select! {
            result = servo.command_gripper(target, limits, period) => {
                panic!("command finished before cancellation at {index:#06x}: {result:?}");
            }
            () = async {
                let offset = received.await.unwrap();
                loop {
                    if bus.plant.lock().unwrap().tx[offset..].iter().any(|f| f.id().raw() == 0x18a) {
                        break;
                    }
                    tokio::time::sleep(period).await;
                }
            } => {}
        }
    }

    let bus = Bus::new();
    let source = tokio::spawn(bus.clone().feedback());
    let (cfg, tool) = gp80_fixture();
    let mut hw = ArmBus::new(bus.clone(), cfg).unwrap();
    hw.initialize().await.unwrap();
    let mut arm = common::arm();
    arm.set_tool(Some(tool));
    let mut servo = hw.enable_hold(arm, axes()).await.unwrap();
    let low = GripperLimits {
        width_speed_m_s: 0.1,
        width_acceleration_m_s2: 0.2,
        max_torque_permille: 100,
    };
    let high = GripperLimits {
        max_torque_permille: 500,
        ..low
    };
    let period = Duration::from_millis(4);
    let closed = (0.2_f64 * 16777216.).round() as i32;
    let open = ((0.03825_f64 - 0.01) / -0.05 * 16777216.).round() as i32;
    let check = |target: i32, ceiling: u16| {
        let plant = bus.plant.lock().unwrap();
        assert_eq!(plant.od[&(15, 0x457a, 0)], target.to_le_bytes());
        assert_eq!(plant.od[&(15, 0x4572, 0)], ceiling.to_le_bytes());
    };
    servo.command_gripper(Closed, low, period).await.unwrap();

    cancel_at(&mut servo, &bus, Open, high, 0x4581, false).await;
    check(closed, 100);
    bus.plant.lock().unwrap().ignore_write_once = Some((15, 0x457a, 0));
    let error = servo.command_gripper(Open, high, period).await.unwrap_err();
    assert!(error.to_string().contains("target read-back mismatch"));
    check(closed, 100);

    cancel_at(&mut servo, &bus, Open, high, 0x457a, true).await;
    check(open, 100);
    cancel_at(&mut servo, &bus, Open, high, 0x4572, false).await;
    check(open, 500);

    // After the unacknowledged increase, a retry reads the drive's actual
    // ceiling. A subsequent reduction must take effect before the new target.
    cancel_at(&mut servo, &bus, Closed, low, 0x4581, false).await;
    check(open, 100);
    let offset = bus.plant.lock().unwrap().tx.len();
    servo.command_gripper(Closed, low, period).await.unwrap();
    check(closed, 100);
    let plant = bus.plant.lock().unwrap();
    let torque_requests: Vec<_> = plant.tx[offset..]
        .iter()
        .filter(|f| f.id().raw() == 0x60f && f.data()[1..4] == [0x72, 0x45, 0])
        .map(|f| f.data()[0])
        .collect();
    assert_eq!(torque_requests, [0x40]); // Unchanged ceiling was read once.
    source.abort();
}

#[tokio::test]
async fn gripper_confirms_drive_mode_when_the_displayed_pdo_lags() {
    use hex_arm::hardware::{GripperLimits, GripperTarget};
    let bus = Bus::new();
    let source = tokio::spawn(bus.clone().feedback());
    let (cfg, tool) = gp80_fixture();
    let mut hw = ArmBus::new(bus.clone(), cfg).unwrap();
    hw.initialize().await.unwrap();
    let mut arm = common::arm();
    arm.set_tool(Some(tool));
    let mut servo = hw.enable_hold(arm, axes()).await.unwrap();
    let period = Duration::from_millis(4);
    let low = GripperLimits {
        width_speed_m_s: 0.1,
        width_acceleration_m_s2: 0.2,
        max_torque_permille: 100,
    };
    let high = GripperLimits {
        max_torque_permille: 500,
        ..low
    };
    servo
        .command_gripper(GripperTarget::Closed, low, period)
        .await
        .unwrap();

    // The next command has written its target when the drive leaves PP. The
    // host still sees its last PP status while completing the target upload.
    let (seen, received) = tokio::sync::oneshot::channel();
    {
        let mut plant = bus.plant.lock().unwrap();
        plant.suppress_tool_status = true;
        plant.suppress_tool_reply = Some((0x457a, true, seen));
    }
    let disturb = async {
        tokio::time::timeout(Duration::from_secs(1), received)
            .await
            .unwrap()
            .unwrap();
        let mut plant = bus.plant.lock().unwrap();
        plant.mode[2] = 0;
        let mut reply = [0x43, 0x7a, 0x45, 0, 0, 0, 0, 0];
        reply[4..].copy_from_slice(&plant.od[&(15, 0x457a, 0)]);
        bus.inject(0x58f, &reply, false);
    };
    let ((), result) = tokio::join!(
        disturb,
        servo.command_gripper(GripperTarget::Open, high, period)
    );
    assert!(
        result
            .unwrap_err()
            .to_string()
            .contains("gripper session or mode changed")
    );
    assert_eq!(
        bus.plant.lock().unwrap().od[&(15, 0x4572, 0)],
        100u16.to_le_bytes()
    );

    // Immediate retry must select the enable path from the actual Disabled
    // register. Release its reply and allow the fresh confirmation PDO.
    let (seen, received) = tokio::sync::oneshot::channel();
    bus.plant.lock().unwrap().suppress_tool_reply = Some((0x4401, false, seen));
    let confirm = async {
        tokio::time::timeout(Duration::from_secs(1), received)
            .await
            .unwrap()
            .unwrap();
        let mut plant = bus.plant.lock().unwrap();
        assert_eq!(plant.mode[2], 1);
        assert_eq!(plant.od[&(15, 0x4572, 0)], 100u16.to_le_bytes());
        plant.suppress_tool_status = false;
        bus.inject(0x58f, &[0x60, 1, 0x44, 0, 0, 0, 0, 0], false);
    };
    let ((), result) = tokio::join!(
        confirm,
        servo.command_gripper(GripperTarget::Open, high, period)
    );
    result.unwrap();
    assert_eq!(
        bus.plant.lock().unwrap().od[&(15, 0x4572, 0)],
        500u16.to_le_bytes()
    );
    source.abort();
}

#[tokio::test]
async fn external_reference_preserves_routed_samples_deadlines_and_explicit_torque() {
    use std::f64::consts::TAU;
    use std::time::Instant;
    let bus = Bus::new();
    let source = tokio::spawn(bus.clone().feedback());
    let mut cfg = config();
    cfg.profile = PdoProfile::from_event_timer_ms(20).unwrap();
    let map = cfg.mapping;
    let mut arm = ArmBus::new(bus.clone(), cfg).unwrap();
    assert_eq!(
        arm.identify_arm()
            .await
            .unwrap()
            .iter()
            .map(|n| n.node_id)
            .collect::<Vec<_>>(),
        [1, 2]
    );
    arm.initialize().await.unwrap();
    let state = arm.checked_node_status(1).unwrap();
    assert_eq!(
        state.logic,
        Some(hex_arm::hardware::MeowMotorLogic::Disabled)
    );
    let mut point = ExternalReference {
        position_rad: vec![0.; 2],
        velocity_rad_s: vec![0.; 2],
        kp_nm_per_rad: Some(vec![2., 3.]),
        kd_nm_s_per_rad: Some(vec![0.2, 0.1]),
        feedforward_nm: Some(vec![0.4, 0.12]),
        valid_until: Instant::now() + Duration::from_secs(1),
    };
    let mut servo = arm
        .enable_external(
            common::arm(),
            axes(),
            &[1.; 2],
            &[3.; 2],
            &[0.01; 2],
            &point,
        )
        .await
        .unwrap();
    for (q, dq) in [(0.02, 0.1), (0.04, 0.), (0.02, -0.1), (0., 0.)] {
        point.position_rad[0] = q;
        point.velocity_rad_s[0] = dq;
        let report = servo.track_reference(&point).await.unwrap();
        assert_eq!(report.reference.position, point.position_rad);
        assert_eq!(report.reference.velocity, point.velocity_rad_s);
        assert_eq!(servo.commanded_feedforward_nm(), &[0.4, 0.12]);
        assert_eq!(servo.commanded_friction_nm(), &[0.; 2]);
        let expected = CompressedMitTarget {
            position: (-q / TAU) as f32,
            velocity: (-dq / TAU) as f32,
            kp: (4. * TAU) as f32,
            kd: (0.4 * TAU) as f32,
            torque: -0.8,
        }
        .to_le_bytes(&map);
        let plant = bus.plant.lock().unwrap();
        let frame = plant
            .tx
            .iter()
            .rev()
            .find(|f| f.id().raw() == 0x18a)
            .unwrap();
        assert_eq!(&frame.data()[..8], &expected);
    }
    let mut snapshot = servo.checked_node_status(1).unwrap();
    assert!(snapshot.connection.last_tpdo1.is_some() && snapshot.connection.last_tpdo2.is_some());
    assert_eq!(snapshot.measurements.torque_permille, Some(0));
    snapshot.measurements.torque_permille = Some(250);
    let calibrated = axes()[0].feedback(&snapshot, 40.).unwrap();
    assert_eq!(calibrated.effort_nm, Some(-5.));
    assert_eq!(calibrated.position_rad, Some(0.));
    let mut invalid = point.clone();
    invalid.position_rad[0] = f64::NAN;
    assert!(servo.track_reference(&invalid).await.is_err());
    invalid = point.clone();
    invalid.kp_nm_per_rad = Some(vec![-1., 0.]);
    assert!(servo.track_reference(&invalid).await.is_err());
    invalid = point.clone();
    invalid.feedforward_nm = Some(vec![0., 4.]);
    assert!(servo.track_reference(&invalid).await.is_err());
    servo
        .set_reference_gravity(hex_arm::Vector3::new(0., 0., -9.80665), &[0.; 2])
        .unwrap();
    let _ = servo.track_reference(&point).await.unwrap();
    assert_eq!(servo.commanded_feedforward_nm(), &[0.4, 0.12]);
    point.feedforward_nm = None;
    point.valid_until = Instant::now() + Duration::from_millis(20);
    let report = servo.track_reference(&point).await.unwrap();
    assert_eq!(report.commanded_gravity_nm, vec![0.; 2]);
    assert_eq!(
        report.requested_gravity_nm,
        common::arm().gravity_effort(&report.measured_q).unwrap()
    );
    tokio::time::sleep(Duration::from_millis(22)).await;
    let before = bus.plant.lock().unwrap().tx.len();
    assert!(
        servo
            .tick()
            .await
            .unwrap_err()
            .to_string()
            .contains("expired")
    );
    assert!(servo.track_reference(&point).await.is_err());
    bus.plant
        .lock()
        .unwrap()
        .assert_only_heartbeats_since(before);
    drop(servo);
    arm.shutdown().await.unwrap();
    arm.shutdown().await.unwrap();
    source.abort();
}

#[tokio::test]
async fn shutdown_confirms_all_drives_before_cleanup_and_retries_readback() {
    let bus = Bus::new();
    let source = tokio::spawn(bus.clone().feedback());
    let mut arm = ArmBus::new(bus.clone(), config()).unwrap();
    let expected = ((10u32 << 16) | 250).to_le_bytes().to_vec();
    let entry = |id| (id, 0x1016, 1);
    bus.plant
        .lock()
        .unwrap()
        .od
        .insert(entry(15), expected.clone());
    arm.initialize().await.unwrap();
    bus.plant.lock().unwrap().abort_write_once = Some((2, 0x4401, 0));
    assert!(arm.shutdown().await.is_err());
    {
        let plant = bus.plant.lock().unwrap();
        for id in NODES {
            assert_eq!(plant.od[&entry(id)], expected);
        }
    }
    let heartbeat_count = || {
        bus.plant
            .lock()
            .unwrap()
            .tx
            .iter()
            .filter(|f| f.id().raw() == 0x70a)
            .count()
    };
    let stopped_count = heartbeat_count();
    tokio::time::sleep(Duration::from_millis(80)).await;
    assert_eq!(
        heartbeat_count(),
        stopped_count,
        "unconfirmed disable must stop the owned producer"
    );
    bus.plant.lock().unwrap().ignore_write_once = Some(entry(2));
    assert!(
        arm.shutdown()
            .await
            .unwrap_err()
            .to_string()
            .contains("not confirmed")
    );
    assert!(arm.initialize().await.is_err());
    arm.shutdown().await.unwrap();
    let plant = bus.plant.lock().unwrap();
    assert_eq!(plant.od[&entry(1)], [0; 4]);
    assert_eq!(plant.od[&entry(2)], [0; 4]);
    assert_eq!(plant.od[&entry(15)], expected);
    source.abort();
}

#[tokio::test]
async fn foreign_heartbeat_consumer_prevents_configuration_writes() {
    let bus = Bus::new();
    let source = tokio::spawn(bus.clone().feedback());
    bus.plant
        .lock()
        .unwrap()
        .od
        .insert((2, 0x1016, 1), ((12u32 << 16) | 250).to_le_bytes().into());
    let mut arm = ArmBus::new(bus.clone(), config()).unwrap();
    assert!(
        arm.initialize()
            .await
            .unwrap_err()
            .to_string()
            .contains("another host")
    );
    arm.shutdown().await.unwrap();
    let plant = bus.plant.lock().unwrap();
    assert!(plant.tx.iter().all(|frame| frame.id().raw() == 0x70a
        || ((0x601..=0x67f).contains(&frame.id().raw()) && frame.data()[0] == 0x40)));
    source.abort();
}

#[tokio::test]
async fn refreshing_device_identity_reads_physical_serial_and_keeps_initialization_fence() {
    let bus = Bus::new();
    let source = tokio::spawn(bus.clone().feedback());
    let mut arm = ArmBus::new(bus.clone(), config()).unwrap();
    arm.identify_arm().await.unwrap();
    arm.initialize().await.unwrap();
    arm.identify_arm().await.unwrap();
    assert!(arm.checked_node_status(2).is_ok());
    bus.plant
        .lock()
        .unwrap()
        .od
        .insert((2, 0x1018, 4), 55u32.to_le_bytes().into());
    assert!(
        arm.identify_arm()
            .await
            .unwrap_err()
            .to_string()
            .contains("physical motor identity")
    );
    assert!(arm.checked_node_status(2).is_err());
    assert!(
        arm.initialize()
            .await
            .unwrap_err()
            .to_string()
            .contains("physical motor identity")
    );
    source.abort();
}
