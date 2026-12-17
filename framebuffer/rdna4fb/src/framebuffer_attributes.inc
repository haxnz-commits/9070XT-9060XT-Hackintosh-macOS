// framebuffer_attributes.inc — part of framebuffer.cpp: framebuffer attributes, connections and EDID access
// ---------------------------------------------------------------------------
// IOFramebuffer — attributes / connection
// ---------------------------------------------------------------------------

IOReturn RDNA4FB::getAttribute(IOSelect attribute, uintptr_t *value) {
	switch (attribute) {
		// local patch: no hardware mirroring (the pipes cannot scan one another's plane; a "Hardware Mirror" display froze on its last
		// image) and no mirroring by default: macOS extends, and a mirror the user picks is done in software.
		case kIOMirrorDefaultAttribute:
			if (value) *value = 0;
			return kIOReturnSuccess;
		case kIOMirrorAttribute:
			return kIOReturnUnsupported;
		case kIOHardwareCursorAttribute:
			// Report the DCN cursor plane when armed; otherwise force the
			// software cursor.
			cursorAutoOffer();   // 0.0.52b
			if (value) *value = (hwCursorReady && hwCursorOffered) ? 1 : 0;   // Armed but not offered with one display
			return kIOReturnSuccess;
		default: {
			const IOReturn r = super::getAttribute(attribute, value);
			if (r != kIOReturnSuccess) hdrNote('g', attribute, 0);
			return r;
		}
	}
}

IOReturn RDNA4FB::setAttribute(IOSelect attribute, uintptr_t value) {
	if (attribute == kIOMirrorAttribute) return kIOReturnUnsupported;      // local patch: no hardware mirroring
	// (S3 resume) in a boot armed for the kernel driver's S3 resume, the SYSTEM sleep request (0) and the wake that follows it touch
	// no hardware here: the kernel driver saves the card before the sleep and re-creates the display after it (this path's AUX and stream
	// writes would run on a card that is not set up yet, next to that driver's own link training). IOFramebuffer still gets its events:
	// without kIOFBNotifyDidPowerOn its paging state stays false after a system sleep and every WindowServer call into this frame buffer
	// waits forever (IOFramebuffer::_extEntry). No writer admission either: nothing is written. Display sleep (doze, 1 <-> 2) is unchanged.
	// IOFramebuffer sends the request as kIOPowerStateAttribute ('pwrs'; its own setAttribute turns that into kIOPowerAttribute and
	// calls back). 0.0.39 looked only at kIOPowerAttribute, AFTER the first call had already met the writer admission below - which is
	// refused while the kernel driver owns the display (live 160 Hz pair): the request ended there as Busy, no event was reported, and
	// WindowServer waited in IOFramebuffer::_extEntry again (28 Nov 03:54, watchdog after 120 s). Both forms are answered here now.
	if ((attribute == kIOPowerAttribute || attribute == kIOPowerStateAttribute) && s3ResumeBoot && (value == 0 || s3WasAsleep)) {
		if (value == 0) {
			if (!s3WasAsleep) handleEvent(kIOFBNotifyWillPowerOff);
			s3WasAsleep = true;
			FBLOG("power: S3 RESUME boot: system sleep request: no hardware action here");
		} else if (value >= 2) {
			s3WasAsleep = false;
			displayPowerOn = true; displayPowerStreamReg = 0;
			handleEvent(kIOFBNotifyDidPowerOn);
			FBLOG("power: S3 RESUME boot: power-on after the system sleep: no hardware action here (the kernel driver lit the display); frame buffer marked powered");
		}
		return kIOReturnSuccess;
	}
	if ((attribute == kIOPowerAttribute || attribute == kIOPowerStateAttribute) &&
	    rdna4dpms::held_power_allowed(dpWriters.held(), dpWriters.closing(), dpMode.phase() == n48dpmode2::Live160)) {
		if (attribute == kIOPowerStateAttribute) return super::setAttribute(attribute, value);
		bool handled = false;
		const IOReturn hr = setDisplayPowerHeld(value >= 2, true, &handled);
		if (handled) return hr;
	}
	n48fbw::Admission admission(dpWriters);
	if (!admission) return kIOReturnBusy;
	switch (attribute) {
		case kIOPowerAttribute:
			// IOFramebuffer asks the subclass to carry out its power state
			// change here: 0 = off, 1 = doze, 2 = on. Doze and off both mean
			// "stop showing pixels"; the framebuffer contents survive either
			// way since we never power gate anything.
			if (value >= 2) {
				setDisplayPower(true);
				handleEvent(kIOFBNotifyDidPowerOn);
			} else {
				handleEvent(kIOFBNotifyWillPowerOff);
				setDisplayPower(false);
			}
			return kIOReturnSuccess;
		default: {
			const IOReturn r = super::setAttribute(attribute, value);
			if (r != kIOReturnSuccess || attribute == kIOFBHDRMetaDataAttribute) hdrNote('s', attribute, value);
			return r;
		}
	}
}

IOItemCount RDNA4FB::getConnectionCount() {
	return 1;
}

IOReturn RDNA4FB::getAttributeForConnection(IOIndex connectIndex, IOSelect attribute,
                                               uintptr_t *value) {
	switch (attribute) {
		case kConnectionEnable:
			if (value) *value = 1;
			return kIOReturnSuccess;
		case kConnectionCheckEnable:
			if (value) *value = 1;
			return kIOReturnSuccess;
		case kConnectionFlags:
			if (value) *value = 0;
			return kIOReturnSuccess;
		case kConnectionSupportsHLDDCSense:
			// Success (no value) tells IODisplay it may call hasDDCConnect()
			// and getDDCBlock() for the real EDID.
			return edidLen ? kIOReturnSuccess : kIOReturnUnsupported;
		// (HDR stage 1, switch bit kSwConnect) the colour depths and modes of the connection. The framebuffer is still 8 bpc.
		case kConnectionColorDepthsSupported:
		case kConnectionControllerDepthsSupported:
			if (!hdrOn(rdna4hdr::kSwConnect)) break;
			if (value) *value = kIODisplayRGBColorComponentBits8 | kIODisplayRGBColorComponentBits10;
			return kIOReturnSuccess;
		case kConnectionControllerColorDepth:
			if (!hdrOn(rdna4hdr::kSwConnect)) break;
			if (value) *value = __atomic_load_n(&fbDepthIndex, __ATOMIC_ACQUIRE) ? kIODisplayRGBColorComponentBits10 : kIODisplayRGBColorComponentBits8;
			return kIOReturnSuccess;
		case kConnectionColorModesSupported:
		case kConnectionColorMode:
			if (!hdrOn(rdna4hdr::kSwConnect)) break;
			if (value) *value = 0x00000001;   // kIODisplayColorModeRGB
			return kIOReturnSuccess;
		default:
			break;
	}
	{
		const IOReturn r = super::getAttributeForConnection(connectIndex, attribute, value);
		if (r != kIOReturnSuccess) hdrNote('c', attribute, 0);
		return r;
	}
}

IOReturn RDNA4FB::setAttributeForConnection(IOIndex connectIndex, IOSelect attribute,
                                               uintptr_t value) {
	if (attribute == kConnectionPower && s3ResumeBoot && s3WasAsleep) return kIOReturnSuccess;
	if (attribute == kConnectionPower &&
	    rdna4dpms::held_power_allowed(dpWriters.held(), dpWriters.closing(), dpMode.phase() == n48dpmode2::Live160)) {
		bool handled = false;
		const IOReturn hr = setDisplayPowerHeld(value != 0, false, &handled);
		if (handled) return hr;
	}
	n48fbw::Admission admission(dpWriters);
	if (!admission) return kIOReturnBusy;
	switch (attribute) {
		case kConnectionPower:
			// Display-off path used by IODisplay (Energy Saver display
			// sleep): 0 = off, nonzero = on.
			setDisplayPower(value != 0);
			return kIOReturnSuccess;
		default: {
			const IOReturn r = super::setAttributeForConnection(connectIndex, attribute, value);
			if (r != kIOReturnSuccess || attribute == kIOFBHDRMetaDataAttribute) hdrNote('t', attribute, value);
			return r;
		}
	}
}

// ---------------------------------------------------------------------------
// IOFramebuffer — DDC/EDID
// ---------------------------------------------------------------------------

bool RDNA4FB::hasDDCConnect(IOIndex connectIndex) {
	return connectIndex == 0 && edidLen != 0;
}

IOReturn RDNA4FB::getDDCBlock(IOIndex connectIndex, UInt32 blockNumber,
                                 IOSelect blockType, IOOptionBits options,
                                 UInt8 *data, IOByteCount *length) {
	if (connectIndex != 0 || blockType != kIODDCBlockTypeEDID || !data || !length)
		return kIOReturnUnsupported;

	// One-based block number: divide the validated cache before multiplying.
	size_t offset=0, n=0;
	// macOS sees the base block alone (no extension blocks exist for it). Built here, from the cache as it is NOW.
	// (HDR stage 1, switch bit kSwEdid) a monitor with the ST 2084 HDR block gets base + one CTA block that holds only the
	// colorimetry and HDR static metadata blocks (hdrcaps.hpp edid_view). Not before the EDID cache is complete.
	if (!edidFull && edidLen >= 128 && (hdrSwitch & rdna4hdr::kSwEdid) && hdrDecide(false) == 3u) {
		static uint32_t logged = 0;
		if (!__atomic_exchange_n(&logged, 1u, __ATOMIC_ACQ_REL))
			FBLOG("edid: macOS gets the base block + the HDR block view (256 bytes; cached %u bytes)", (unsigned)edidLen);
		if (!EdidAux::cachedBlockRange(blockNumber, sizeof(hdrEdid), *length, offset, n))
			return kIOReturnNotFound;
		memcpy(data, hdrEdid + offset, n);
		*length = n;
		return kIOReturnSuccess;
	}
	uint8_t monitor[128];
	if (!edidFull && edidLen >= 128 && rdna4_edid_base_only(edidData, edidLen, monitor)) {
		if (!edidMonitorLogged) {
			edidMonitorLogged = true;
			FBLOG("edid: macOS gets the base block only (cached %u bytes, %u extension block(s) withheld; physical size %u x %u cm)",
			      (unsigned)edidLen, (unsigned)edidData[126], (unsigned)edidData[21], (unsigned)edidData[22]);
		}
		if (!EdidAux::cachedBlockRange(blockNumber, sizeof(monitor), *length, offset, n))
			return kIOReturnNotFound;
		memcpy(data, monitor + offset, n);
		*length = n;
		return kIOReturnSuccess;
	}
	if (!EdidAux::cachedBlockRange(blockNumber, edidLen, *length, offset, n))
		return kIOReturnNotFound;
	memcpy(data, edidData + offset, n);
	*length = n;
	return kIOReturnSuccess;
}
