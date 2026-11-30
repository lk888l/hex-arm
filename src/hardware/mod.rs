//! Meow Motor transport. Commissioning configures PDOs and heartbeat monitoring.
//! Motor mode changes are requested explicitly through the arm and gripper control interfaces.
pub mod firefly_y6_bare;
mod friction;
pub use friction::{FrictionOptions, HandGuidingSource};
mod gripper;
pub use gripper::{Gr80Limits, Gr80State, Gr80Target, GripperLimits, GripperState, GripperTarget};
mod lifecycle;
mod servo;
use crate::{Error, Result, invalid};
use can_transport::{CanBus, CanFrame};
use futures::future::join_all;
pub use hex_motor::cia402::PdoProfile;
pub use hex_motor::meow_motor::{CompressedMitMapping, MeowMotorLiveState, MeowMotorLogic};
pub use hex_motor::types::MotorIdentity;
use hex_motor::{
    canopen::sdo,
    meow_motor::{
        MeowFactoryCalibration, MeowFrictionCalibration, MeowMotorCanSettingsStatus, MeowMotorInfo,
        MeowMotorInitializeOptions, MeowMotorLifecycle, MeowMotorManager, MeowMotorManagerOptions,
        MeowMotorSharedPdoNode, SharedHostPdoConfig, build_compressed_mit_setup_sdo_writes,
        build_max_torque_sdo_write, host_tpdo_cob_id, pdo_frame_kind,
    },
};
pub use servo::{
    AxisControl, CycleReport, Direction, ExternalReference, GoalTolerance, JointFeedback, Servo,
    feedback_model_positions,
};
use std::{
    collections::{BTreeMap, HashSet},
    sync::Arc,
    time::Duration,
};

const MAX_SHARED_AXES: usize = 8;

/// A separate pair of COB-IDs lets an auxiliary drive keep its own command channels.
#[derive(Debug, Clone, Copy)]
pub struct ToolNode {
    pub node_id: u8,
    pub pdo_host_id: u8,
    /// Optional installation calibration for one independent tool joint.
    pub encoder: Option<ToolEncoder>,
}

#[derive(Debug, Clone, Copy)]
pub struct ToolEncoder {
    pub joint_index: usize,
    /// Signed joint travel per revolution of the reported output shaft (m/rev or rad/rev).
    pub units_per_rev: f64,
    /// Tool joint coordinate at encoder zero (m or rad).
    pub offset: f64,
}

#[derive(Debug, Clone)]
pub struct BusConfig {
    /// Same ordering as the URDF arm joints. One 8-byte command lane per node.
    pub arm_nodes: Vec<u8>,
    pub host_id: u8,
    pub tool: Option<ToolNode>,
    pub profile: PdoProfile,
    pub mapping: CompressedMitMapping,
    pub brs: bool,
    /// Broadcast the host heartbeat and set each motor's `0x1016:01` timeout to 250 ms.
    /// False preserves existing consumer settings during commissioning.
    pub manage_heartbeat: bool,
}

impl BusConfig {
    pub fn firefly_y6(tool_node: Option<u8>) -> Self {
        Self {
            arm_nodes: vec![1, 2, 3, 4, 5, 6],
            host_id: 10,
            tool: tool_node.map(|node_id| ToolNode {
                node_id,
                pdo_host_id: 0x11,
                encoder: None,
            }),
            profile: PdoProfile::from_event_timer_ms(4).expect("4 ms is a valid TPDO period"),
            mapping: CompressedMitMapping {
                torque_min: -32.,
                torque_max: 32.,
                kp_max: 1000.,
                kd_max: 200.,
                ..Default::default()
            },
            brs: true,
            manage_heartbeat: true,
        }
    }

    fn validate(&self) -> Result<()> {
        let n = self.arm_nodes.len();
        if !(1..=MAX_SHARED_AXES).contains(&n) {
            return Err(invalid(format!(
                "shared arm PDO requires 1..={MAX_SHARED_AXES} axes"
            )));
        }
        let mut ids = HashSet::new();
        for id in self.arm_nodes.iter().copied().chain([self.host_id]).chain(
            self.tool
                .into_iter()
                .flat_map(|t| [t.node_id, t.pdo_host_id]),
        ) {
            if !(1..=127).contains(&id) || !ids.insert(id) {
                return Err(invalid(format!(
                    "invalid or conflicting node/producer ID {id}"
                )));
            }
        }
        build_compressed_mit_setup_sdo_writes(&self.mapping).map_err(|e| invalid(e.to_string()))?;
        if self.mapping.torque_min > 0. || self.mapping.torque_max < 0. {
            return Err(invalid("compressed torque range must contain zero"));
        }
        if self.mapping.kp_min != 0. || self.mapping.kd_min != 0. {
            return Err(invalid("PD gain ranges must begin at zero"));
        }
        if let Some(e) = self.tool.and_then(|t| t.encoder)
            && (!e.units_per_rev.is_finite() || e.units_per_rev == 0. || !e.offset.is_finite())
        {
            return Err(invalid("invalid tool encoder calibration"));
        }
        Ok(())
    }
}

pub struct ArmBus {
    bus: Arc<dyn CanBus>,
    manager: Option<Arc<MeowMotorManager>>,
    owned_consumers: HashSet<u8>,
    heartbeat: Option<tokio::task::JoinHandle<()>>,
    commissioned: bool,
    closing: bool,
    identity_fence: Vec<MeowMotorInfo>,
    config: BusConfig,
    position_feedback_max_age: Duration,
    arm_max_torque_permille: BTreeMap<u8, u16>,
    /// Session epoch and NMT revision captured after successful initialization.
    fences: Vec<(u64, u64)>,
    /// Factory calibration results in arm lane order, committed together with the fences.
    arm_calibrations: Vec<MeowFactoryCalibration>,
    options: MeowMotorManagerOptions,
}

impl ArmBus {
    pub fn new(bus: Arc<dyn CanBus>, config: BusConfig) -> Result<Self> {
        Self::new_with_arm_torque_limits(bus, config, &[])
    }

    /// Configure drive-side total output torque ceilings for Firefly Y6 arm motors.
    /// Each pair is (CAN node ID 1..=6, permille of that motor's peak torque 0..=1000).
    /// Each ID must name a configured arm motor and may occur only once.
    /// `initialize` writes and verifies the specified limits while the drives are
    /// Disabled. Omitted motors retain their device settings.
    pub fn new_with_arm_torque_limits(
        bus: Arc<dyn CanBus>,
        config: BusConfig,
        limits_by_node: &[(u8, u16)],
    ) -> Result<Self> {
        config.validate()?;
        let mut arm_max_torque_permille = BTreeMap::new();
        for &(id, limit) in limits_by_node {
            if !(1..=6).contains(&id) || !config.arm_nodes.contains(&id) {
                return Err(node_error(
                    id,
                    "expected a configured arm motor with ID 1 through 6",
                ));
            }
            build_max_torque_sdo_write(limit).map_err(|e| node_error(id, e.to_string()))?;
            if arm_max_torque_permille.insert(id, limit).is_some() {
                return Err(node_error(id, "duplicate arm motor torque limit"));
            }
        }
        if (!bus.capabilities().fd && (config.brs || config.arm_nodes.len() > 1))
            || bus.capabilities().max_dlen < config.arm_nodes.len() * 8
        {
            return Err(invalid("bus cannot carry the configured shared PDO"));
        }
        let options = MeowMotorManagerOptions {
            heartbeat_node_id: config.host_id,
            consumer_heartbeat_timeout: Duration::from_millis(250),
            // Owned by the arm session so an unconfirmed disable can stop the producer.
            broadcast_heartbeat: false,
            auto_identify: false,
            ..Default::default()
        };
        let manager = MeowMotorManager::new(bus.clone(), options.clone())?;
        let position_feedback_max_age =
            position_feedback_max_age(config.profile, options.initialized_stale_threshold);
        Ok(Self {
            bus,
            manager: Some(Arc::new(manager)),
            owned_consumers: HashSet::new(),
            heartbeat: None,
            commissioned: false,
            closing: false,
            identity_fence: Vec::new(),
            config,
            position_feedback_max_age,
            arm_max_torque_permille,
            fences: Vec::new(),
            arm_calibrations: Vec::new(),
            options,
        })
    }

    pub fn inventory(&self) -> Vec<MeowMotorInfo> {
        self.manager.as_ref().map(|m| m.list()).unwrap_or_default()
    }
    pub fn node_status(&self, node: u8) -> Result<MeowMotorLiveState> {
        Ok(self.manager()?.status(node)?)
    }

    /// Read the drive's current factory calibration over SDO without updating the arm cache.
    pub async fn factory_calibration(&self, id: u8) -> Result<MeowFactoryCalibration> {
        Ok(self.manager()?.read_factory_calibration(id).await?)
    }

    /// The configured arm node's calibration from the last successful initialization.
    /// A missing or invalid factory block retains the motor driver's diagnostic reason.
    pub fn cached_factory_calibration(&self, id: u8) -> Result<&MeowFactoryCalibration> {
        let index = self.calibration_index(id)?;
        Ok(&self.arm_calibrations[index])
    }

    /// Re-read an initialized arm node's complete calibration for subsequent servo use.
    pub async fn refresh_factory_calibration(&mut self, id: u8) -> Result<&MeowFactoryCalibration> {
        let index = self.calibration_index(id)?;
        let calibration = self.manager()?.read_factory_calibration(id).await?;
        self.calibration_index(id)?;
        self.arm_calibrations[index] = calibration;
        Ok(&self.arm_calibrations[index])
    }

    fn calibration_index(&self, id: u8) -> Result<usize> {
        let index = self
            .config
            .arm_nodes
            .iter()
            .position(|&node| node == id)
            .ok_or_else(|| node_error(id, "expected a configured arm motor"))?;
        let fence = self
            .fences
            .get(index)
            .ok_or_else(|| node_error(id, "arm calibration requires successful initialization"))?;
        let state = self.manager()?.status(id)?;
        if *fence != (state.session_epoch, state.nmt_revision)
            || !state.lifecycle.is_ready()
            || !state.connection.online
        {
            return Err(node_error(
                id,
                "initialized calibration session has changed",
            ));
        }
        Ok(index)
    }

    // The servo validates each node's session when it obtains the cycle's feedback.
    pub(super) fn static_friction_for_axis(&self, index: usize) -> Option<MeowFrictionCalibration> {
        self.arm_calibrations.get(index)?.valid()?.friction
    }

    fn tool_feedback(&self, tool: &crate::ToolModel) -> Result<Option<Vec<f64>>> {
        let Some(node) = self.config.tool else {
            return Ok(None);
        };
        let Some(encoder) = node.encoder else {
            return Ok(None);
        };
        let joint = tool
            .joints()
            .get(encoder.joint_index)
            .ok_or_else(|| invalid("unknown tool encoder joint"))?;
        let state = self.checked_state(self.config.arm_nodes.len(), node.node_id)?;
        let rev = state
            .measurements
            .position
            .ok_or_else(|| node_error(node.node_id, "missing tool encoder feedback"))?;
        let q = if tool.gripper_kind().is_some() {
            encoder.gripper_positions(rev, tool, node.node_id)?.1
        } else {
            let q = encoder
                .units_per_rev
                .mul_add(rev.to_revolutions(), encoder.offset);
            if !q.is_finite() {
                return Err(invalid("non-finite tool encoder position"));
            }
            q.clamp(joint.lower, joint.upper)
        };
        if q != tool.positions()[encoder.joint_index] {
            let mut positions = tool.positions().to_vec();
            positions[encoder.joint_index] = q;
            return Ok(Some(positions));
        }
        Ok(None)
    }

    fn update_tool(&self, model: &mut crate::ArmModel) -> Result<()> {
        if let Some(tool) = model.tool()
            && let Some(positions) = self.tool_feedback(tool)?
        {
            model
                .tool_mut()
                .expect("mounted tool")
                .set_positions(&positions)?;
        }
        Ok(())
    }

    fn nodes(&self) -> impl Iterator<Item = u8> + '_ {
        self.config
            .arm_nodes
            .iter()
            .copied()
            .chain(self.config.tool.map(|t| t.node_id))
    }

    /// Preflight all selected nodes before the first configuration write. The
    /// motor driver's bounded parallel batch preserves per-node SDO ordering and
    /// checks both PDO maps and fresh Disabled feedback after NMT Operational.
    pub async fn initialize(&mut self) -> Result<()> {
        // A failed or cancelled attempt must not authorize a hold using old confirmations.
        self.fences.clear();
        self.arm_calibrations.clear();
        if self.closing {
            return Err(invalid("arm bus is shutting down"));
        }
        let ids: Vec<_> = self.nodes().collect();
        let checks = join_all(ids.iter().map(|&id| self.preflight(id))).await;
        batch_result(ids.iter().copied().zip(checks))?;

        self.verify_identity_fence()?;
        if self.identity_fence.is_empty() {
            let inventory = self.inventory();
            for &id in &self.config.arm_nodes {
                self.identity_fence.push(
                    inventory
                        .iter()
                        .find(|i| i.node_id == id && i.identity.is_some())
                        .cloned()
                        .ok_or_else(|| node_error(id, "missing confirmed arm identity"))?,
                );
            }
        }
        let reads = join_all(
            self.identity_fence
                .iter()
                .map(|info| self.readback_identity(info)),
        )
        .await;
        batch_result(
            self.identity_fence
                .iter()
                .map(|info| info.node_id)
                .zip(reads),
        )?;
        self.check_heartbeat_ownership(&ids).await?;
        self.start_heartbeat()?;
        self.commissioned = true;
        let manager = self.manager()?;
        let arm = self.initialize_pdo_group(manager, &self.config.arm_nodes, self.config.host_id);
        let tool = async {
            match &self.config.tool {
                Some(tool) => {
                    self.initialize_pdo_group(
                        manager,
                        std::slice::from_ref(&tool.node_id),
                        tool.pdo_host_id,
                    )
                    .await
                }
                None => Vec::new(),
            }
        };
        // Keep at most eight drives configuring concurrently on the bus.
        let (mut results, tool_results) = if ids.len() > 8 {
            (arm.await, tool.await)
        } else {
            tokio::join!(arm, tool)
        };
        results.extend(tool_results);
        results.sort_unstable_by_key(|(id, _)| *id);
        batch_result(results)?;
        let fences = ids
            .iter()
            .map(|&id| self.disabled_session(id))
            .collect::<Result<Vec<_>>>()?;
        if !self.arm_max_torque_permille.is_empty() {
            let writes = self
                .arm_max_torque_permille
                .iter()
                .map(|(&id, &limit)| manager.set_max_torque(id, limit));
            let results = join_all(writes).await;
            batch_result(self.arm_max_torque_permille.keys().copied().zip(results))?;
        }
        let arm_ids = &self.config.arm_nodes;
        let reads = join_all(
            arm_ids
                .iter()
                .map(|&id| manager.read_factory_calibration(id)),
        )
        .await;
        let calibrations = batch_result(
            arm_ids.iter().copied().zip(
                reads
                    .into_iter()
                    .map(|r| r.map_err(|e| format!("read factory calibration 0x4001: {e}"))),
            ),
        )?;
        for (&id, &fence) in ids.iter().zip(&fences) {
            if self.disabled_session(id)? != fence {
                return Err(node_error(
                    id,
                    "drive session changed during initialization",
                ));
            }
        }
        self.arm_calibrations = calibrations;
        self.fences = fences;
        Ok(())
    }

    async fn initialize_pdo_group(
        &self,
        manager: &MeowMotorManager,
        nodes: &[u8],
        host_node_id: u8,
    ) -> Vec<(u8, hex_motor::Result<()>)> {
        let pending: Vec<_> = nodes
            .iter()
            .copied()
            .enumerate()
            .filter(|&(_, id)| !manager.status(id).is_ok_and(|s| s.lifecycle.is_ready()))
            .collect();
        if pending.len() == nodes.len() {
            let group: Vec<_> = nodes
                .iter()
                .map(|&node_id| MeowMotorSharedPdoNode {
                    node_id,
                    compressed_mit_mapping: self.config.mapping,
                    configure_consumer_heartbeat: self.config.manage_heartbeat,
                })
                .collect();
            return manager
                .initialize_many_with_shared_pdo(&group, self.config.profile, host_node_id)
                .await;
        }

        // Passing only missing nodes to the batch API would renumber their PDO slots.
        join_all(pending.into_iter().map(|(slot, id)| async move {
            let options = MeowMotorInitializeOptions {
                pdo_profile: self.config.profile,
                configure_consumer_heartbeat: self.config.manage_heartbeat,
                shared_host_pdo: Some(SharedHostPdoConfig {
                    host_node_id,
                    motor_slot: slot as u8,
                    total_motors: nodes.len() as u8,
                    compressed_mit_mapping: self.config.mapping,
                }),
            };
            (id, manager.initialize_with_options(id, options).await)
        }))
        .await
    }

    fn disabled_session(&self, id: u8) -> Result<(u64, u64)> {
        let state = self.manager()?.status(id)?;
        if !state.lifecycle.is_ready()
            || state.logic != Some(MeowMotorLogic::Disabled)
            || !state.connection.online
        {
            return Err(node_error(
                id,
                "expected online Disabled feedback after initialization",
            ));
        }
        Ok((state.session_epoch, state.nmt_revision))
    }

    async fn identify_node(&self, id: u8) -> Result<()> {
        let manager = self.manager()?;
        let mut events = manager.subscribe_events();
        tokio::time::timeout(self.options.nmt_confirm_timeout, async {
            loop {
                if manager
                    .status(id)
                    .is_ok_and(|s| s.connection.online && s.connection.last_heartbeat.is_some())
                {
                    break;
                }
                let _ = events.recv().await;
            }
        })
        .await
        .map_err(|_| node_error(id, "timed out waiting for the first heartbeat"))?;
        let existing = manager.list().into_iter().find(|x| x.node_id == id);
        if !existing.as_ref().is_some_and(|x| {
            x.model.is_some()
                && matches!(x.can_settings, MeowMotorCanSettingsStatus::Available(_))
                && matches!(
                    x.lifecycle,
                    MeowMotorLifecycle::Initialized
                        | MeowMotorLifecycle::Identified
                        | MeowMotorLifecycle::NeedsReinit { .. }
                )
        }) {
            manager.identify(id).await?;
        }
        Ok(())
    }

    async fn preflight(&self, id: u8) -> Result<()> {
        // An SDO identity reply does not mark a node online in hex-motor.
        // Subscribe first so a first heartbeat cannot slip between the check and wait.
        self.identify_node(id).await?;
        let bus = self.bus.as_ref();
        let timeout = Some(self.options.sdo_timeout);
        let mode = sdo::upload_u8(bus, id, 0x4402, 0, timeout).await?;
        let error = sdo::upload_u16(bus, id, 0x453F, 0, timeout).await?;
        if mode != 0 || error != 0 {
            return Err(node_error(
                id,
                format!(
                    "configuration requires an idle drive, observed mode 0x{mode:02X}, error 0x{error:04X}"
                ),
            ));
        }
        Ok(())
    }

    fn checked_state(&self, slot: usize, id: u8) -> Result<MeowMotorLiveState> {
        self.check_heartbeat()?;
        let state = self.manager()?.status(id)?;
        if self.fences.get(slot) != Some(&(state.session_epoch, state.nmt_revision))
            || !state.lifecycle.is_ready()
            || !state.connection.online
            || state
                .connection
                .last_tpdo2
                .is_none_or(|t| t.elapsed() > self.options.initialized_stale_threshold)
        {
            return Err(node_error(
                id,
                "PDO feedback is stale or the initialized session has changed",
            ));
        }
        if state
            .connection
            .last_tpdo1
            .is_none_or(|t| t.elapsed() > self.position_feedback_max_age)
        {
            return Err(node_error(id, "TPDO1 position feedback is stale"));
        }
        Ok(state)
    }

    async fn send_host_pdo(&self, index: u8, data: &[u8]) -> Result<()> {
        let id = host_tpdo_cob_id(self.config.host_id, index)?;
        let frame = match pdo_frame_kind(data.len(), self.config.brs) {
            can_transport::FrameKind::Fd { brs } => CanFrame::new_fd(id, data, brs)?,
            _ => CanFrame::new_data(id, data)?,
        };
        self.bus.send(frame).await?;
        Ok(())
    }

    /// Release the configured tool independently, including when no servo is running.
    pub async fn disable_tool(&mut self) -> Result<()> {
        let tool = self
            .config
            .tool
            .ok_or_else(|| invalid("no tool node configured"))?;
        self.manager()?.disable(tool.node_id).await?;
        Ok(())
    }

    /// Explicit operator release of the arm only. Never called by tick, planning,
    /// error handling or Drop. Each node's individual outcome is preserved.
    pub async fn disable_arm(&mut self) -> Result<()> {
        self.disable_commissioned(&self.config.arm_nodes.clone())
            .await
    }
}

impl Drop for ArmBus {
    fn drop(&mut self) {
        if let Some(task) = self.heartbeat.take() {
            task.abort();
        }
    }
}

fn batch_result<T, E: std::fmt::Display>(
    results: impl IntoIterator<Item = (u8, std::result::Result<T, E>)>,
) -> Result<Vec<T>> {
    let mut values = Vec::new();
    let mut errors = Vec::new();
    for (id, result) in results {
        match result {
            Ok(value) => values.push(value),
            Err(e) => errors.push((id, e.to_string())),
        }
    }
    if errors.is_empty() {
        Ok(values)
    } else {
        Err(Error::Batch(errors))
    }
}

fn node_error(id: u8, message: impl Into<String>) -> Error {
    Error::Node {
        node: id,
        reason: message.into(),
    }
}

fn position_feedback_max_age(
    profile: PdoProfile,
    initialized_stale_threshold: Duration,
) -> Duration {
    let period = Duration::from_millis(u64::from(profile.event_timer_ms()));
    (3 * period).min(initialized_stale_threshold)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn position_feedback_age_tracks_profile_period_and_session_timeout() {
        let session_timeout = MeowMotorManagerOptions::default().initialized_stale_threshold;
        for (period_ms, expected_age_ms) in
            [(1, 3), (4, 12), (20, 60), (66, 198), (67, 200), (100, 200)]
        {
            let profile = PdoProfile::from_event_timer_ms(period_ms).unwrap();
            assert_eq!(
                position_feedback_max_age(profile, session_timeout),
                Duration::from_millis(expected_age_ms)
            );
        }
    }
}
