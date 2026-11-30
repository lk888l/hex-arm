//! Read-only commissioning checks and confirmed release for external controllers.
use super::*;
use hex_motor::canopen::{
    heartbeat::{build_heartbeat_frame, encode_consumer_heartbeat_entry},
    nmt::NmtState,
};

impl ArmBus {
    pub(super) fn check_heartbeat(&self) -> Result<()> {
        if self
            .heartbeat
            .as_ref()
            .is_some_and(|task| task.is_finished())
        {
            return Err(invalid(
                "host heartbeat producer stopped after a transport failure",
            ));
        }
        Ok(())
    }

    pub(super) fn start_heartbeat(&mut self) -> Result<()> {
        self.check_heartbeat()?;
        if !self.config.manage_heartbeat || self.heartbeat.is_some() {
            return Ok(());
        }
        let frame = build_heartbeat_frame(self.config.host_id, NmtState::Operational)?;
        let bus = self.bus.clone();
        let period = self.options.heartbeat_period;
        self.heartbeat = Some(tokio::spawn(async move {
            let mut timer = tokio::time::interval(period);
            timer.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
            loop {
                timer.tick().await;
                if !matches!(
                    tokio::time::timeout(period, bus.send(frame)).await,
                    Ok(Ok(()))
                ) {
                    break;
                }
            }
        }));
        Ok(())
    }

    async fn stop_heartbeat(&mut self) {
        if let Some(task) = self.heartbeat.take() {
            task.abort();
            let _ = task.await;
        }
    }

    pub(super) async fn unconfirmed_disable(&mut self) {
        self.closing = true;
        // Keep consumers armed: absence of host frames is now the device-side backstop.
        self.stop_heartbeat().await;
    }

    pub(super) fn manager(&self) -> Result<&Arc<MeowMotorManager>> {
        self.manager
            .as_ref()
            .ok_or_else(|| invalid("arm bus is closed"))
    }

    /// Identify the configured arm in joint order without configuring PDOs or changing modes.
    /// A subsequent initialize rechecks the selected devices and the discovery session.
    pub async fn identify_arm(&mut self) -> Result<Vec<MeowMotorInfo>> {
        // No activation based on a stale identification after an error or cancellation.
        let previous_fences = std::mem::take(&mut self.fences);
        let ids = &self.config.arm_nodes;
        let checks = join_all(ids.iter().map(|&id| self.identify_node(id))).await;
        batch_result(ids.iter().copied().zip(checks))?;
        let inventory = self.inventory();
        let arm = ids
            .iter()
            .map(|&id| {
                inventory
                    .iter()
                    .find(|i| i.node_id == id && i.online && i.identity.is_some())
                    .cloned()
                    .ok_or_else(|| node_error(id, "missing identified motor"))
            })
            .collect::<Result<Vec<_>>>()?;
        let reads = join_all(arm.iter().map(|info| self.readback_identity(info))).await;
        batch_result(ids.iter().copied().zip(reads))?;
        // Rescanning an active installation must not rebind its commissioned identity
        // or boot session. Replacing an arm requires a new bus and a fresh profile.
        if self.commissioned {
            self.verify_identity_fence()?;
        } else {
            self.identity_fence = arm.clone();
        }
        self.fences = previous_fences;
        Ok(arm)
    }

    /// Read the four CANopen identity words of any arm or auxiliary node. This
    /// performs no configuration writes and does not alter the manager's lifecycle.
    pub async fn read_identity(&self, id: u8) -> Result<MotorIdentity> {
        self.manager()?;
        if !(1..=127).contains(&id) || id == self.config.host_id {
            return Err(node_error(id, "invalid device node ID"));
        }
        let bus = self.bus.as_ref();
        let timeout = Some(self.options.sdo_timeout);
        let read = |sub| sdo::upload_u32(bus, id, 0x1018, sub, timeout);
        Ok(MotorIdentity {
            node_id: id,
            vendor_id: read(1).await?,
            product_code: read(2).await?,
            revision_number: read(3).await?,
            serial_number: read(4).await?,
            product_name: None,
        })
    }

    pub(super) async fn readback_identity(&self, info: &MeowMotorInfo) -> Result<()> {
        let id = info.node_id;
        let expected = info
            .identity
            .as_ref()
            .ok_or_else(|| node_error(id, "missing motor identity"))?;
        let actual = self.read_identity(id).await?;
        if actual.vendor_id != expected.vendor_id
            || actual.product_code != expected.product_code
            || actual.revision_number != expected.revision_number
            || actual.serial_number != expected.serial_number
        {
            return Err(node_error(id, "physical motor identity changed"));
        }
        let state = self.node_status(id)?;
        if !state.connection.online || state.session_epoch != info.session_epoch {
            return Err(node_error(
                id,
                "motor boot session changed during identification",
            ));
        }
        Ok(())
    }

    fn verify_motor_identity(&self, id: u8, inventory: &[MeowMotorInfo]) -> Result<()> {
        if let Some(expected) = self.identity_fence.iter().find(|i| i.node_id == id)
            && !inventory.iter().any(|i| {
                i.node_id == id
                    && i.online
                    && i.identity == expected.identity
                    && i.session_epoch == expected.session_epoch
            })
        {
            return Err(node_error(
                id,
                "identified motor or its boot session changed",
            ));
        }
        Ok(())
    }

    pub(super) fn verify_identity_fence(&self) -> Result<()> {
        let inventory = self.inventory();
        for expected in &self.identity_fence {
            self.verify_motor_identity(expected.node_id, &inventory)?;
        }
        Ok(())
    }

    /// A hardware snapshot fenced by the current initialized session and both PDO ages.
    /// Includes raw torque in permille of the motor peak, temperatures and fault detail.
    pub fn checked_node_status(&self, id: u8) -> Result<MeowMotorLiveState> {
        let slot = self
            .nodes()
            .position(|n| n == id)
            .ok_or_else(|| node_error(id, "node is not configured"))?;
        self.checked_state(slot, id)
    }

    /// Raw motor torque at 1000 permille; divide by the installation's raw/physical
    /// torque scale and apply joint direction to convert feedback to joint-side N·m.
    pub async fn peak_torque_nm(&self, id: u8) -> Result<f64> {
        self.manager()?;
        if !self.config.arm_nodes.contains(&id) {
            return Err(node_error(id, "unknown arm motor"));
        }
        let peak = sdo::upload_f32(
            self.bus.as_ref(),
            id,
            0x4576,
            0,
            Some(self.options.sdo_timeout),
        )
        .await?;
        if !peak.is_finite() || peak <= 0. {
            return Err(node_error(id, "invalid peak torque"));
        }
        Ok(f64::from(peak))
    }

    /// Explicitly clear faulted motors only after confirming no selected drive is active.
    pub async fn clear_arm_faults(&mut self) -> Result<()> {
        if self.closing {
            return Err(invalid("arm bus is shutting down"));
        }
        self.verify_identity_fence()?;
        let reads = join_all(
            self.identity_fence
                .iter()
                .map(|info| self.readback_identity(info)),
        )
        .await;
        batch_result(self.identity_fence.iter().map(|i| i.node_id).zip(reads))?;
        let bus = self.bus.as_ref();
        let timeout = Some(self.options.sdo_timeout);
        let mut faulted = Vec::new();
        for &id in &self.config.arm_nodes {
            let mode = sdo::upload_u8(bus, id, 0x4402, 0, timeout).await?;
            let detail = sdo::upload_u16(bus, id, 0x453f, 0, timeout).await?;
            if mode != 0 && !matches!(mode, 0xa1..=0xa6 | 0xaf) {
                return Err(node_error(
                    id,
                    "fault clear requires all selected drives disabled or faulted",
                ));
            }
            if mode != 0 || detail != 0 {
                faulted.push(id);
            }
        }
        let manager = self.manager()?;
        let results = join_all(faulted.iter().map(|&id| manager.clear_error(id))).await;
        batch_result(faulted.iter().copied().zip(results)).map(drop)
    }

    fn consumer_entry(&self) -> u32 {
        encode_consumer_heartbeat_entry(
            self.config.host_id,
            self.options.consumer_heartbeat_timeout.as_millis() as u16,
        )
    }

    pub(super) async fn check_heartbeat_ownership(&mut self, ids: &[u8]) -> Result<()> {
        if !self.config.manage_heartbeat {
            return Ok(());
        }
        let expected = self.consumer_entry();
        let mut new = Vec::new();
        for &id in ids {
            let actual = sdo::upload_u32(
                self.bus.as_ref(),
                id,
                0x1016,
                1,
                Some(self.options.sdo_timeout),
            )
            .await?;
            if actual == 0 {
                new.push(id);
            } else if actual != expected {
                return Err(node_error(id, "heartbeat consumer belongs to another host"));
            }
        }
        // Record before initialization can write or be cancelled. A zero entry is
        // harmless during cleanup; an existing matching entry belongs to its installer.
        self.owned_consumers.extend(new);
        Ok(())
    }

    pub(super) async fn disable_commissioned(&mut self, ids: &[u8]) -> Result<()> {
        if !self.commissioned {
            return Err(invalid("no commissioned drive session to disable"));
        }
        let manager = self.manager()?;
        let inventory = self.inventory();
        let arm: &ArmBus = self;
        let results = join_all(ids.iter().map(|&id| {
            let checked = self.verify_motor_identity(id, &inventory);
            let uncertain = self
                .fences
                .is_empty()
                .then(|| self.identity_fence.iter().find(|i| i.node_id == id))
                .flatten();
            async move {
                checked?;
                if let Some(expected) = uncertain {
                    arm.readback_identity(expected).await?;
                }
                manager.disable(id).await?;
                Ok::<(), crate::Error>(())
            }
        }))
        .await;
        let result = batch_result(ids.iter().copied().zip(results)).map(drop);
        if result.is_err() {
            self.unconfirmed_disable().await;
        }
        result
    }

    /// End this session; confirm every selected drive disabled before releasing any
    /// heartbeat consumer installed here. Unconfirmed disable stops the owned host
    /// heartbeat, leaving consumers armed as the independent hardware backstop. A
    /// failed call remains retryable. Successful shutdown also closes the listeners.
    pub async fn shutdown(&mut self) -> Result<()> {
        if self.manager.is_none() {
            return Ok(());
        }
        self.closing = true;
        if self.commissioned {
            let ids: Vec<_> = self.nodes().collect();
            self.disable_commissioned(&ids).await?;
            let expected = self.consumer_entry();
            let timeout = Some(self.options.sdo_timeout);
            let bus = self.bus.as_ref();
            for id in ids {
                if !self.owned_consumers.contains(&id) {
                    continue;
                }
                let current = sdo::upload_u32(bus, id, 0x1016, 1, timeout).await?;
                if current != 0 {
                    if current != expected {
                        return Err(node_error(id, "heartbeat consumer changed during session"));
                    }
                    sdo::download_u32(bus, id, 0x1016, 1, 0, timeout).await?;
                    if sdo::upload_u32(bus, id, 0x1016, 1, timeout).await? != 0 {
                        return Err(node_error(id, "heartbeat consumer release not confirmed"));
                    }
                }
                self.owned_consumers.remove(&id);
            }
        }
        self.fences.clear();
        self.arm_calibrations.clear();
        self.stop_heartbeat().await;
        self.manager.take();
        Ok(())
    }
}
