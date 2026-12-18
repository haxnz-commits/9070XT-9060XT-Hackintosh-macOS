// Navi48BringupNativeBoot.inc — part of Navi48Bringup.cpp: nativeBoot(), the activation at the end of start() that brings the displays, the Metal nub and the accelerator up before WindowServer's first display look, with its NVRAM readers and helpers.
// roadmap-4k160 844 (N1, "native boot"): the activation that the userland service com.navi48.desktop-startup performs ~25 s after
// boot (and that needs a WindowServer restart, so the user has to wait at the login window) is done HERE, at the end of start().
// Measured on 0.0.843: WindowServer starts 7 s after boot but configures NO display until this start() returns (the PCI device is
// busy), which happens ~20 s after boot; macOS configures the DisplayPort display 0.3 s later. So everything published before the
// return is in place when WindowServer looks for the first time: no restart, the login window comes up on the GPU.
// The sequence is exactly the service's (recorded from its log, n1/startup-boot-150129.txt), through the same verb dispatcher:
//   the second display from scratch (firmware commands 8 / 10 / 12, disp2 timing / connect / plane / show / crc / fbhold on instance 2,
//   fbpublish 2) -> the Metal nub -> adopt -> AGDC -> framebuffer name -> arm -> the "not headless" marker the Metal bundle reads.
// Switch: NVRAM navi48-nativeboot=1 (set with `nvram`; absent = this function does nothing and the service works as before). Never
// in a safe boot. Every wait is bounded. A failed step stops the sequence and leaves what was already published (there is no
// withdraw); the property Navi48,NativeBoot tells the service which case it is ("active" = verify only; "failed:<step>" = nothing
// more can be done on this boot).
namespace {
// 845: read ONCE and kept (the one-trial guard removes the NVRAM variable while this start() is still running: 844's second read
// found it gone and skipped the activation).
bool nb_nvram_read(const char *name, bool defaultOn);
uint32_t nb_nvram_u32(const char *name);
bool nb_switch_on(const char *name);
bool nb_nvram_on() {
	static uint32_t latched = 0;      // 0 = not read yet, 1 = off, 2 = on (start() is single-threaded for these two callers)
	if (latched == 0) {
		const uint32_t lateMode = __atomic_load_n(&gS3LateStart, __ATOMIC_ACQUIRE);   // 1 = the late start after S3 never takes the desktop; 0.1.19: 2 = it tries to
		// Boot-arg navi48-n44=18 = the RX 9060 XT desktop step from the boot-args alone (a board whose NVRAM loses what macOS
		// writes: XFX tester 2 Dec). The boot guard cannot switch a boot-arg off: the way back is removing it from config.plist.
		uint32_t n44 = 0;
		const bool n44Desk = PE_parse_boot_argn("navi48-n44", &n44, sizeof(n44)) && n44 == 18u;
		// (from the k27 test build, liberator-kit step 20) on macOS 27 the NVRAM variable reads as absent (29 Nov: "switch 0"), so there
		// the boot-arg navi48-nativeboot=1 also switches the desktop on. macOS 26 keeps NVRAM only (the boot guard's way back).
		uint32_t nbArg = 0;
		const bool os27Arg = n48kc::is_macos27(version_major) && PE_parse_boot_argn("navi48-nativeboot", &nbArg, sizeof(nbArg)) && nbArg == 1u;
		latched = (lateMode != 1u && (n44Desk || os27Arg || nb_nvram_read("navi48-nativeboot"))) ? 2u : 1u;
		if (n44Desk && lateMode != 1u) N48LOG("native-boot: boot-arg navi48-n44=18: the desktop step is on from the boot-args (NVRAM navi48-nativeboot not needed)");
		if (os27Arg && lateMode != 1u) N48LOG("native-boot: macOS 27 (Darwin %d): boot-arg navi48-nativeboot=1 switches the desktop on", version_major);
		if (lateMode == 1u) N48LOG("s3-late: this start is the late start after a wake from S3: the native desktop is off whatever NVRAM says");
		if (lateMode >= 2u) N48LOG("s3-late: this start is the late start after a wake from S3 WITH the native desktop activation (navi48-s3probe=%u, cold light level %u): NVRAM navi48-nativeboot reads %u; no firmware lit a display",
		                           lateMode == 3u ? 5u : 4u, gS3LightLevel, latched == 2u ? 1u : 0u);
	}
	return latched == 2u;
}
// 851 (N3): NVRAM navi48-bootrates=1: after a native boot the driver starts the first rate transition itself (n48dcn::dpWantBootArm).
// Latched at the same early point as the native-boot switch, for the same reason: the guard writes both back to 0 as soon as the
// driver shows a state, and writes each to 1 again only after a boot in which it worked.
bool nb_rates_on() {
	static uint32_t latched = 0;
	if (latched == 0) latched = nb_nvram_read("navi48-bootrates") ? 2u : 1u;
	return latched == 2u;
}
// 858 (C3 M-B2): NVRAM navi48-dp2boot=1: with no HDMI display and a DisplayPort sink on connector 2, the native boot builds the second
// DisplayPort link, its plane and its macOS display (instance 1 = display index 2). One-shot like the others (the guard writes it to 0).
bool nb_dp2_on() {
	static uint32_t latched = 0;
	if (latched == 0) latched = nb_nvram_read("navi48-dp2boot") ? 2u : 1u;
	return latched == 2u;
}
// 873: a small decimal number from NVRAM (at most four digits since 907: navi48-gfxmin is in MHz; anything else = 0)
// macOS 27 (Liberator's NVRAM service) has no /options entries for our variables while this driver starts (29 Nov and 4 Dec boots:
// navi48-nativeboot, -dp2boot, -bootrates, -vcnhint all absent in the kernel, present for `nvram` in user space later). There a numeric switch
// that /options does not hold is taken from the boot-args line under the same name (navi48-dp2boot=1, ...). macOS 26 reads NVRAM only.
static bool nb_os27_arg(const char *name, uint32_t &v) {
	if (!n48kc::is_macos27(version_major)) return false;
	uint32_t a = 0;
	if (!PE_parse_boot_argn(name, &a, sizeof(a))) return false;
	v = a; return true;
}
uint32_t nb_nvram_u32(const char *name) {
	uint32_t v = 0; bool ok = false;
	if (IORegistryEntry *options = IORegistryEntry::fromPath("/options", gIODTPlane)) {
		if (OSObject *value = options->copyProperty(name)) {
			const char *text = nullptr; unsigned length = 0;
			if (OSData *data = OSDynamicCast(OSData, value)) { text = static_cast<const char *>(data->getBytesNoCopy()); length = data->getLength(); }
			else if (OSString *s = OSDynamicCast(OSString, value)) { text = s->getCStringNoCopy(); length = s->getLength(); }
			while (text && length > 0 && text[length - 1] == 0) --length;
			ok = text && length >= 1 && length <= 4;
			for (unsigned i = 0; ok && i < length; ++i) { if (text[i] < '0' || text[i] > '9') ok = false; else v = v * 10u + (uint32_t)(text[i] - '0'); }
			value->release();
		}
		options->release();
	}
	if (!ok) { uint32_t a = 0; if (nb_os27_arg(name, a) && a <= 9999u) return a; }
	return ok ? v : 0u;
}
// 10 Dec 2026: a layout switch that is ON when nobody set it (n48e2r::switch_on): the driver reads the monitors and decides by itself.
// Set in NVRAM (or, when NVRAM does not hold it, on the boot-args line) it says what it says: 1 = on, 0 = off.
bool nb_switch_on(const char *name) {
	bool present = false;
	if (IORegistryEntry *options = IORegistryEntry::fromPath("/options", gIODTPlane)) {
		if (OSObject *value = options->copyProperty(name)) { present = true; value->release(); }
		options->release();
	}
	uint32_t v = present ? nb_nvram_u32(name) : 0u;
	if (!present && (nb_os27_arg(name, v) || PE_parse_boot_argn(name, &v, sizeof(v)))) present = true;
	const bool on = n48e2r::switch_on(present, v);
	if (present) N48LOG("native-boot: switch %s is set to %u: %s", name, v, on ? "on" : "OFF");
	return on;
}
// 895: a short text from NVRAM (returns its length, 0 = absent / too long); same two value types as nb_nvram_read
size_t nb_nvram_text(const char *name, char *out, size_t cap) {
	size_t got = 0;
	if (IORegistryEntry *options = IORegistryEntry::fromPath("/options", gIODTPlane)) {
		if (OSObject *value = options->copyProperty(name)) {
			const char *text = nullptr; unsigned length = 0;
			if (OSData *data = OSDynamicCast(OSData, value)) { text = static_cast<const char *>(data->getBytesNoCopy()); length = data->getLength(); }
			else if (OSString *s = OSDynamicCast(OSString, value)) { text = s->getCStringNoCopy(); length = s->getLength(); }
			if (text && length >= 1 && length <= cap) { memcpy(out, text, length); got = length; }
			value->release();
		}
		options->release();
	}
	return got;
}
bool nb_nvram_read(const char *name, bool defaultOn) {
	bool on = defaultOn;
	bool found = false;
	if (IORegistryEntry *options = IORegistryEntry::fromPath("/options", gIODTPlane)) {
		if (OSObject *value = options->copyProperty(name)) {
			const char *text = nullptr; unsigned length = 0;
			if (OSData *data = OSDynamicCast(OSData, value)) { text = static_cast<const char *>(data->getBytesNoCopy()); length = data->getLength(); }
			else if (OSString *s = OSDynamicCast(OSString, value)) { text = s->getCStringNoCopy(); length = s->getLength(); }
			on = text && length >= 1 && text[0] == '1' && (length == 1 || text[1] == 0);
			found = true;
			value->release();
		}
		options->release();
	}
	if (!found) { uint32_t a = 0; if (nb_os27_arg(name, a)) on = a == 1u; }
	return on;
}
// The framebuffer driver of the DisplayPort display, a sibling under the same PCI device, with the EDID property `key` published
// (850: the DisplayPort monitor's own EDID is the requirement; the HDMI display's "EDID,DDC3" only says that a second display exists).
bool nb_framebuffer_ready(IOService *pci, const char *key) {
	bool ready = false;
	if (OSIterator *it = pci->getChildIterator(gIOServicePlane)) {
		while (OSObject *o = it->getNextObject())
			if (IOService *s = OSDynamicCast(IOService, o))
				if (s->metaCast("RDNA4FB") && s->getProperty(key)) ready = true;
		it->release();
	}
	return ready;
}
// (ports step 1) a string property of the framebuffer driver (RDNA4FB) on the PCI device; false when absent / not a string
static bool nb_framebuffer_string(IOService *pci, const char *key, char *out, size_t cap) {
	bool found = false;
	if (out && cap) out[0] = 0;
	if (!pci || !out || cap < 2) return false;
	if (OSIterator *it = pci->getChildIterator(gIOServicePlane)) {
		while (OSObject *o = it->getNextObject())
			if (IOService *s = OSDynamicCast(IOService, o))
				if (!found && s->metaCast("RDNA4FB"))
					if (OSString *str = OSDynamicCast(OSString, s->getProperty(key))) { strlcpy(out, str->getCStringNoCopy(), cap); found = true; }
		it->release();
	}
	return found;
}
// 981: the class names of the drivers on the PCI device, for the deferral's log lines (buf holds 240 bytes)
void nb_children(IOService *pci, char *buf) {
	const size_t cap = 240;
	buf[0] = 0;
	if (!pci) { snprintf(buf, cap, "no PCI device"); return; }
	size_t at = 0;
	if (OSIterator *it = pci->getChildIterator(gIOServicePlane)) {
		while (OSObject *o = it->getNextObject()) {
			IOService *s = OSDynamicCast(IOService, o);
			if (!s) continue;
			const OSMetaClass *mc = s->getMetaClass();
			const char *name = mc ? mc->getClassName() : "?";
			if (at < cap - 1) { const int n = snprintf(buf + at, cap - at, "%s%s", at ? ", " : "", name); if (n > 0) at += static_cast<size_t>(n); }
			if (at >= cap) break;
		}
		it->release();
	}
	if (!buf[0]) snprintf(buf, cap, "none");
}
// 878: the bytes of that EDID property (at most `cap`); 0 = none
uint32_t nb_framebuffer_edid(IOService *pci, const char *key, uint8_t *buf, uint32_t cap) {
	uint32_t n = 0;
	if (OSIterator *it = pci->getChildIterator(gIOServicePlane)) {
		while (OSObject *o = it->getNextObject())
			if (IOService *s = OSDynamicCast(IOService, o))
				if (s->metaCast("RDNA4FB"))
					if (OSObject *p = s->copyProperty(key)) {
						if (OSData *d = OSDynamicCast(OSData, p)) { n = d->getLength() < cap ? d->getLength() : cap; if (n) memcpy(buf, d->getBytesNoCopy(), n); }
						p->release();
					}
		it->release();
	}
	return n;
}
bool nb_marker_create() {
	vfs_context_t ctx = vfs_context_create(nullptr);
	if (!ctx) return false;
	vnode_t vp = NULLVP;
	// 848: vnode_open takes the KERNEL's open flags (FREAD = 1, FWRITE = 2), not open(2)'s access mode. 847 passed O_WRONLY (= 1 = FREAD),
	// so the file was opened for reading, and the FWRITE close took the vnode's write count below zero: panic "vnode_rele_ext: writecount -ve"
	// (16:37 boot, after every activation step before the marker had passed). Open and close with the same flag.
	const int rc = vnode_open("/private/tmp/n48m-headless-no", FWRITE | O_CREAT | O_EXCL | O_NOFOLLOW, 0644, 0, &vp, ctx);
	if (rc == 0 && vp != NULLVP) (void)vnode_close(vp, FWRITE, ctx);
	vfs_context_rele(ctx);
	if (rc != 0) N48LOG("native-boot: marker file: vnode_open = %d", rc);
	return rc == 0;
}
}   // namespace

// 858: instance 1's GPU-composited scanout latch (amd/native_disp.cpp n48m6flip1_latched_on) is ON for a boot with the switch (the boot-arg is not set).
bool navi48_dp2boot_on(void) { return nb_dp2_on(); }

// 981 (rc4k): RDNA4FB has matched on OUR PCI device: the deferred activation runs once, on the notification's thread.
bool Navi48Bringup::nativeBootFbPublished(void *target, void *, IOService *newService, IONotifier *) {
	Navi48Bringup *self = static_cast<Navi48Bringup *>(target);
	if (!self || !newService) return true;
	if (newService->getProvider() != self->getProvider()) return true;
	if (!OSCompareAndSwap(1, 2, &self->nbFbDefer)) return true;
	N48LOG("native-boot: RDNA4FB has matched (uptime %llu ms): the deferred activation runs now", (unsigned long long)(n48::hw_hook_uptime_us() / 1000ull));
	self->nativeBoot();
	return true;
}
// 981 (rc4k): 300 s without RDNA4FB: nothing was changed, the firmware picture stays (no acceleration on this boot).
void Navi48Bringup::nativeBootFbTimeoutFire(void *p0, void *) {
	Navi48Bringup *self = static_cast<Navi48Bringup *>(p0);
	if (!self || !OSCompareAndSwap(1, 3, &self->nbFbDefer)) return;
	char kids[240];
	nb_children(self->getProvider(), kids);
	self->setProperty("Navi48,NativeBootNote", "skipped:framebuffer-timeout");
	self->setProperty("Navi48,NativeBoot", "off");
	N48LOG("native-boot: RDNA4FB did not match within 300 s (drivers on the PCI device: %s): skipped, nothing was changed", kids);
}

void Navi48Bringup::nativeBoot() {
	uint32_t safe = 0;
	const bool safeBoot = PE_parse_boot_argn("-x", &safe, sizeof(safe));
	if (safeBoot) { setProperty("Navi48,NativeBoot", "off"); return; }
	const bool switchOn = nb_nvram_on();
	const uint64_t t0 = n48::hw_hook_uptime_us();
	auto ms = [&]() { return (unsigned long long)((n48::hw_hook_uptime_us() - t0) / 1000ull); };
	char why[96], bootNote[160];
	bool mutated = false;      // 845: set right before the first verb that changes anything
	bool foreign = false;      // 879: the native boot of a display that is not the qualified one (set by the role check below)
	auto fail = [&](const char *step, unsigned a, unsigned long long v0, unsigned long long v1) {
		snprintf(bootNote, sizeof(bootNote), "%s:%s a=%u v0=%#llx v1=%#llx ms=%llu", mutated ? "failed" : "skipped", step, a, v0, v1, ms());
		setProperty("Navi48,NativeBootNote", bootNote);
		// 879: with a foreign display a stop is never "off" (the old userland activation knows nothing of it) and never a step the service resumes
		if (foreign) { snprintf(why, sizeof(why), "%s%s", n48role::kForeignStop, step); setProperty("Navi48,NativeBoot", why); }
		else if (mutated) { snprintf(why, sizeof(why), "failed:%s", step); setProperty("Navi48,NativeBoot", why); }
		else setProperty("Navi48,NativeBoot", "off");      // nothing was changed: the userland service activates the old way
		N48LOG("native-boot: %s at %s (%u: %#llx %#llx) after %llu ms%s", mutated ? "STOPPED" : "skipped", step, a, v0, v1, ms(), mutated ? "; nothing is withdrawn" : "; nothing was changed, the service takes over");
	};
	if (switchOn) {
		setProperty("Navi48,NativeBoot", "running");
		N48LOG("native-boot: NVRAM navi48-nativeboot=1: the activation runs inside start()");
		if (amdgpu::tester_desktop() && static_cast<uint32_t>(gBringup.reached) != 17u) { fail("ladder", static_cast<uint32_t>(gBringup.reached), 0, 0); return; }   // 981
		if (targetStage < 17) { fail("preconditions", targetStage, 0, 0); return; }   // 845: no accel-experiment requirement (a legacy boot-arg; the native setup does not use it)
	}

	// 878 (amd/n48_role_pure.h): WHICH display did the firmware light? Reads only, before anything is asked for or changed, and whatever
	// the switch says: a display that is not the one the main display's engines are qualified on gets none of them, and two DisplayPort
	// displays are never handed to the old userland activation.
	IOService *pci = getProvider();
	uint32_t hpdY = 0xffffffffu;
	{
		IpDiscovery::IpEntry dmu {};
		if (ipDiscovery.findIp(IpDiscovery::HwDmu, 0, dmu) && dmu.numBases >= 3) hpdY = regRead32((dmu.bases[2] + n48port::kHpdY) * 4u);
	}
	// The AUX line of the main display from the card's own route table (RDNA4FB "AtomBIOS,ConnectorRoutes", published before it
	// reads any EDID). On the reference board the DisplayPort connector on transmitter i uses AUX line i; an XFX RX 9070 XT (1 Dec 2026)
	// has line 0 on transmitter C and line 2 on transmitter A: RDNA4FB read the monitor's EDID over AUX0 ("EDID,AUX0") while this driver
	// waited for "EDID,AUX2" and would have addressed AUX2 for every transfer. Resolved ONCE, before the EDID is looked for and before
	// any engine of the native boot runs; a regular table changes nothing.
	bool auxResolved = false;
	auto resolveAux = [&]() {
		if (auxResolved || !pci) return;
		char routes[256];
		if (!nb_framebuffer_string(pci, "AtomBIOS,ConnectorRoutes", routes, sizeof(routes))) return;
		auxResolved = true;
		const n48ports::Table t = n48ports::parse(routes);
		if (!t.ok) return;
		uint32_t ddc[n48port::kDpConnectors] = { 0u, 1u, 2u }; bool seen[n48port::kDpConnectors] = { false, false, false }, odd = false;
		for (unsigned i = 0; i < t.count; ++i) {
			const auto &q = t.port[i];
			if (q.kind != n48ports::Kind::DP || q.link < 0 || q.link >= (int)n48port::kDpConnectors) continue;
			if (q.ddc >= n48port::kDpConnectors) { odd = true; continue; }      // a line the exchange does not know: leave everything as it is
			ddc[q.link] = q.ddc; seen[q.link] = true;
			if (q.ddc != (uint32_t)q.link) amdgpu::gPortsIrregular = 1u;
		}
		if (!amdgpu::gPortsIrregular) return;
		const uint32_t real = amdgpu::gPortSwap.on ? amdgpu::gPortSwap.port : n48port::kHome, aux = ddc[real];
		if (odd || !seen[real] || gPortExchangeForcedOff) {
			N48LOG("port: irregular route table (\"%s\") but the AUX line of transmitter %u is not taken from it (%s): nothing changed", routes, real,
			       gPortExchangeForcedOff ? "the exchange is switched off for this boot" : odd ? "a DisplayPort route names a line above 2" : "no DisplayPort route on that transmitter");
			return;
		}
		if (!amdgpu::gPortSwap.on) {      // the monitor sits on the home transmitter: only the AUX / DDC blocks are exchanged
			IpDiscovery::IpEntry e {};
			if (aux == n48port::kHome || !ipDiscovery.findIp(IpDiscovery::HwDmu, 0, e) || e.numBases < 3) { amdgpu::gPortSwap.edidPort = aux; return; }
			amdgpu::gPortSwap.port = n48port::kHome; amdgpu::gPortSwap.seg1 = e.bases[1]; amdgpu::gPortSwap.seg2 = e.bases[2];
			amdgpu::gPortSwap.lo = e.bases[1] + n48port::kWindowLo1; amdgpu::gPortSwap.hi = e.bases[2] + n48port::kWindowHi2;
		}
		amdgpu::gPortSwap.aux = aux; amdgpu::gPortSwap.edidPort = aux;
		__atomic_store_n(&amdgpu::gPortSwap.on, 1u, __ATOMIC_RELEASE);
		setProperty("Navi48,DpAuxLine", static_cast<uint64_t>(aux), 32);
		N48LOG("port: this board's AUX lines differ from its transmitters (lines %u/%u/%u for PHY A/B/C): the monitor on transmitter %u uses AUX line %u; "
		       "AUX / DDC registers exchanged 1<->%u, EDID looked for under %s; second DisplayPort display and main-display move are refused on this board",
		       ddc[0], ddc[1], ddc[2], real, aux, aux, amdgpu::dp_edid_key());
	};
	// (amd/n48_mainhdmi_pure.h) the transmitter the firmware lit is an HDMI connector (a card whose HDMI connectors sit on PHY A..C,
	// booted with no DisplayPort monitor): the main display's EDID is the one RDNA4FB read over that connector's DDC line ("EDID,DDC<line>"),
	// not "EDID,AUX<n>". From the card's own route table and the boot state, ONCE, before the EDID is looked for; reads only. The display is
	// then a FOREIGN one (its firmware mode stays; no rate engine, no rate list). NVRAM navi48-nohdmimain=1 = as before 0.1.115.
	bool hdmiMainResolved = false;
	auto resolveMainHdmi = [&]() {
		if (hdmiMainResolved || amdgpu::main_hdmi() || !pci) return;
		char routes[256];
		if (!nb_framebuffer_string(pci, "AtomBIOS,ConnectorRoutes", routes, sizeof(routes))) return;
		hdmiMainResolved = true;
		const uint32_t real = amdgpu::gPortSwap.on ? amdgpu::gPortSwap.port : n48port::kHome;
		const n48ports::Table table = n48ports::parse(routes);
		uint32_t line = n48mainhdmi::ddc_line(table, real, gBootBeLit, hpdY), phy = real;
		// The HDMI connector on PHY D (the reference RX 9070 XT) with no other monitor plugged; before 0.1.130 that boot found no
		// main display at all (no EDID under "EDID,AUX1"), the native boot stopped and macOS drew the login window without the GPU.
		// NVRAM navi48-nohdmid=1 = as before 0.1.130 (navi48-nohdmimain=1 below turns off both rules).
		if (line == n48mainhdmi::kNone && nb_nvram_u32("navi48-nohdmid") != 1u) {
			line = n48mainhdmi::ddc_line_fourth(table, gBootBeLit, hpdY);
			if (line != n48mainhdmi::kNone) phy = n48mainhdmi::kFourth;
		}
		if (line == n48mainhdmi::kNone) return;
		if (nb_nvram_u32("navi48-nohdmimain") == 1u) {
			setProperty("Navi48,MainHdmi", "off (NVRAM navi48-nohdmimain=1)");
			N48LOG("native-boot: the transmitter the firmware lit (PHY %c) is an HDMI connector, DDC line %u, but NVRAM navi48-nohdmimain=1: as before 0.1.115", n48ports::link_letter((int)phy), line);
			return;
		}
		amdgpu::gMainHdmiDdc = line;
		char mh[96];
		snprintf(mh, sizeof(mh), "HDMI on PHY %c, EDID over DDC line %u (%s); firmware mode, no rate list", n48ports::link_letter((int)phy), line, amdgpu::dp_edid_key());
		setProperty("Navi48,MainHdmi", mh);
		N48LOG("native-boot: the main display is an HDMI monitor: the firmware lit PHY %c (back ends lit %#x, hot-plug pins %#x), its EDID is looked for under %s; "
		       "a foreign display in its firmware mode, no rate engine and no rate list (NVRAM navi48-nohdmimain=1 = off)", n48ports::link_letter((int)phy), gBootBeLit, hpdY, amdgpu::dp_edid_key());
	};
	// 981 (rc4k): tester step 4 only. RDNA4FB not there yet (or boot-arg navi48-test-defer=1) = nothing is asked for and nothing is
	// changed now; this function runs again from RDNA4FB's matched notification, or gives up after 300 s.
	// (from the k27 test build) also on macOS 27 for every card: there RDNA4FB attaches only after this start() has returned
	// (29 Nov: "no RDNA4FB with EDID,AUX1 after 8032 ms"), so the activation has to wait for it.
	if (switchOn && (amdgpu::tester_desktop() || n48kc::is_macos27(version_major)) && pci && nbFbDefer == 0) {
		bool ready = false;
		for (unsigned i = 0; i < 10 && !ready; ++i) { resolveAux(); resolveMainHdmi(); if (!(ready = nb_framebuffer_ready(pci, amdgpu::dp_edid_key()))) IOSleep(100); }
		uint32_t testDefer = 0;
		if (!ready || (PE_parse_boot_argn("navi48-test-defer", &testDefer, sizeof(testDefer)) && testDefer == 1u)) {
			char kids[240];
			nb_children(pci, kids);
			nbFbDefer = 1;
			setProperty("Navi48,NativeBoot", "pending");
			N48LOG("native-boot: RDNA4FB has not published %s (uptime %llu ms; drivers on the PCI device: %s): the activation is DEFERRED until RDNA4FB has matched (at most 300 s)",
			       amdgpu::dp_edid_key(), (unsigned long long)(n48::hw_hook_uptime_us() / 1000ull), kids);
			nbFbTimer = thread_call_allocate(nativeBootFbTimeoutFire, this);
			if (nbFbTimer) { uint64_t deadline = 0; clock_interval_to_deadline(300, NSEC_PER_SEC, &deadline); thread_call_enter_delayed(nbFbTimer, deadline); }
			if (OSDictionary *match = IOService::serviceMatching("RDNA4FB")) {
				nbFbNotifier = IOService::addMatchingNotification(gIOMatchedNotification, match, nativeBootFbPublished, this, nullptr, 100000);
				match->release();
			} else nbFbNotifier = nullptr;
			if (nbFbNotifier) return;
			if (OSCompareAndSwap(1, 3, &nbFbDefer)) {
				setProperty("Navi48,NativeBoot", "off");
				setProperty("Navi48,NativeBootNote", "skipped:no-notification");
				N48LOG("native-boot: no matched notification for RDNA4FB: skipped, nothing was changed");
			}
			return;
		}
	}
	const uint32_t dpSinks = n48role::dp_sinks(hpdY);
	const bool hdmiPlug = n48role::hdmi_plug(hpdY);
	// the DisplayPort framebuffer driver must be attached: it publishes the lit display's EDID (with the switch off and no DisplayPort sink there is nothing to wait for)
	bool fb = false;
	for (unsigned i = 0; i < 80 && pci && (switchOn || dpSinks != 0u); ++i) { resolveAux(); resolveMainHdmi(); if ((fb = nb_framebuffer_ready(pci, amdgpu::dp_edid_key()))) break; IOSleep(100); }
	if (!fb && (switchOn || dpSinks != 0u)) {   // 981 (rc4k): say which drivers ARE on the PCI device when RDNA4FB is not
		char kids[240];
		nb_children(pci, kids);
		N48LOG("native-boot: no RDNA4FB with %s after %llu ms (uptime %llu ms); drivers on the PCI device: %s", amdgpu::dp_edid_key(), ms(),
		       (unsigned long long)(n48::hw_hook_uptime_us() / 1000ull), kids);
	}
	n48role::Info mainInfo { 0u, 0u, 0u, 0u, 0u };
	n48role::Main mainKind = n48role::Main::Unknown;
	if (fb) {
		uint8_t *ed = (uint8_t *)IOMalloc(256);
		if (ed) { const uint32_t n = nb_framebuffer_edid(pci, amdgpu::dp_edid_key(), ed, 256u); mainKind = n48role::classify(ed, n, mainInfo); IOFree(ed, 256); }
	}
	const bool mainHdmi = amdgpu::main_hdmi();
	mainKind = n48mainhdmi::kind(mainKind, mainHdmi);      // an HDMI main display is never the qualified one
	uint32_t foreignArg = 1u;
	const bool foreignOk = !(PE_parse_boot_argn("navi48-foreign", &foreignArg, sizeof(foreignArg)) && foreignArg == 0u);      // boot-arg navi48-foreign=0: 878's refusal
	const n48role::Boot role = n48role::decide(switchOn, mainKind, dpSinks, hdmiPlug, foreignOk);
	foreign = role == n48role::Boot::NativeForeign;
	{
		char md[160];
		snprintf(md, sizeof(md), "%s: %ux%u (%ux%u total, %u kHz) on %s%s; %u DisplayPort sink(s), HDMI %s; switch %u", n48role::main_name(mainKind), mainInfo.w, mainInfo.h, mainInfo.htotal, mainInfo.vtotal,
		         mainInfo.khz, amdgpu::dp_edid_key(), mainHdmi ? " (HDMI main display)" : "", dpSinks, hdmiPlug ? "plugged" : "empty", switchOn ? 1u : 0u);
		setProperty("Navi48,MainDisplay", md);
		N48LOG("native-boot: the display the firmware lit is %s -> %s", md, role == n48role::Boot::Native ? "the native boot" : foreign ? "the native boot of the FOREIGN display (its firmware mode, no rate engines)" : role == n48role::Boot::Off ? "off (the old path)" : n48role::refusal(role));
	}
	if (const char *refused = n48role::refusal(role)) {      // nothing was asked for, nothing was changed: macOS keeps the firmware's picture through the framebuffer driver
		snprintf(bootNote, sizeof(bootNote), "%s: %s display %ux%u %u kHz, %u DisplayPort sink(s); nothing changed", refused, n48role::main_name(mainKind), mainInfo.w, mainInfo.h, mainInfo.khz, dpSinks);
		setProperty("Navi48,NativeBootNote", bootNote);
		setProperty("Navi48,NativeBoot", refused);
		return;
	}
	if (!switchOn) { setProperty("Navi48,NativeBoot", "off"); return; }
	// 879: from here on the rate engines know whose pipe 0 this is (before anything can ask them)
	n48dcn::dpSetMainForeign(foreign);
	if (nb_roleswap_take()) {      // Role swap: which connector carries the qualified 4K, from the EDIDs RDNA4FB read and the hot-plug pins
		bool typed[n48port::kDpConnectors] = {}, sensed[n48port::kDpConnectors] = {};
		uint8_t *ed = (uint8_t *)IOMalloc(256);
		for (uint32_t i = 0; i < n48port::kDpConnectors; ++i) {
			sensed[i] = hpdY != 0xffffffffu && ((hpdY >> (8u * i)) & 1u) != 0u;
			if (!ed || !fb) continue;
			char key[16]; snprintf(key, sizeof(key), "EDID,AUX%u", i);
			n48role::Info inf {};
			typed[i] = n48role::classify(ed, nb_framebuffer_edid(pci, key, ed, 256u), inf) == n48role::Main::Typed;
		}
		if (ed) IOFree(ed, 256);
		const uint32_t lit = amdgpu::gPortSwap.on ? amdgpu::gPortSwap.port : n48port::kHome;
		const n48swap::Decision d = n48swap::decide(true, switchOn, mainHdmi, amdgpu::gPortsIrregular != 0u, lit, mainKind == n48role::Main::Foreign, typed, sensed);
		// The console must already be the 4K's size (this driver at its start, or RDNA4FB, which usually starts first and reads the console then)
		if (!gRoleSwapConsole && nb_framebuffer_ready(pci, "RDNA4,ConsoleResized")) gRoleSwapConsole = true;
		const bool go = d.why == n48swap::Why::Go && gRoleSwapConsole;
		char rs[220];
		snprintf(rs, sizeof(rs), "%s (lit connector %u; qualified EDID on 0/1/2: %u/%u/%u; hot-plug %u/%u/%u; console resized %u)%s", n48swap::why_name(d.why), lit,
		         typed[0], typed[1], typed[2], sensed[0], sensed[1], sensed[2], gRoleSwapConsole, go ? "; waiting for the DAL firmware start" :
		         d.why == n48swap::Why::Go ? "; the console is still the firmware's size: nothing changed" : "; nothing changed");
		setProperty("Navi48,RoleSwap", rs);
		N48LOG("roleswap: %s", rs);
		if (go) {
			gRoleSwapFrom = d.from; gRoleSwapTo = d.to;
			// From here on the boot is the qualified layout: the exchange names the 4K's connector (every engine's "connector 1"), its EDID
			// is the main display's, the 1080p is a second DisplayPort display. The hardware still shows the firmware's display until the
			// light after the DAL firmware start; until then nothing writes a display register.
			IpDiscovery::IpEntry e {};
			if (ipDiscovery.findIp(IpDiscovery::HwDmu, 0, e) && e.numBases >= 3) { amdgpu::gPortSwap.seg1 = e.bases[1]; amdgpu::gPortSwap.seg2 = e.bases[2];
				amdgpu::gPortSwap.lo = e.bases[1] + n48port::kWindowLo1; amdgpu::gPortSwap.hi = e.bases[2] + n48port::kWindowHi2; }
			amdgpu::gPortSwap.port = d.to; amdgpu::gPortSwap.aux = d.to; amdgpu::gPortSwap.edidPort = d.to;
			dcn41_dmub_set_port(d.to);
			__atomic_store_n(&amdgpu::gPortSwap.on, n48port::active(d.to) ? 1u : 0u, __ATOMIC_RELEASE);
			setProperty("Navi48,DpConnector", static_cast<uint64_t>(d.to), 32);
			setProperty("Navi48,DpConnectorExchange", n48port::active(d.to) ? kOSBooleanTrue : kOSBooleanFalse);
			uint8_t *e4 = (uint8_t *)IOMalloc(256);
			if (e4) { mainKind = n48role::classify(e4, nb_framebuffer_edid(pci, amdgpu::dp_edid_key(), e4, 256u), mainInfo); IOFree(e4, 256); }
			foreign = false;
			n48dcn::dpSetMainForeign(false);
			setProperty("Navi48,NativeBootMain", "qualified (role swap)");
			N48LOG("roleswap: the boot goes on as the qualified layout: main display %s %ux%u on connector %u (EDID %s), second display on connector %u",
			       n48role::main_name(mainKind), mainInfo.w, mainInfo.h, d.to, amdgpu::dp_edid_key(), d.from);
		}
	} else if (gRoleSwapConsole) {      // the console was sized for a swap that is not happening: stop cleanly (restart: the switch is 0)
		setProperty("Navi48,RoleSwap", "stage 2: the console was sized for the 4K but the EDIDs do not show the swap layout: activation stopped");
	}
	if (gRoleSwapConsole && gRoleSwapTo >= n48port::kDpConnectors) { fail("roleswap-layout", 0, 0, 0); return; }
	// stage 1b: a second DisplayPort display beside the foreign one. A tester switch until 10 Dec 2026 (NVRAM navi48-foreign2=1); now on unless it is set to 0 (the foreign display alone)
	const bool foreignSecond = foreign && nb_switch_on("navi48-foreign2");
	setProperty("Navi48,NativeBootMain", foreign ? (foreignSecond ? "foreign + second" : "foreign") : "qualified");

	// 0. the accelerator kext (auxiliary collection). The service loads it with kmutil; here the kernel asks for it. Asynchronous.
	const OSReturn kl = OSKextLoadKextWithIdentifier("com.navi48.accelprobe");
	N48LOG("native-boot: accelerator kext load request -> %#x", (unsigned)kl);

	// 0b (845): the accelerator kext must really be loaded BEFORE anything is changed (its classes are registered then); if the load
	// request is not honoured in time the whole activation is skipped and the userland service works as before.
	bool accelLoaded = false;
	for (unsigned i = 0; i < 100; ++i) {
		const OSSymbol *fbName = OSSymbol::withCString("Navi48Framebuffer"), *acName = OSSymbol::withCString("Navi48Accelerator");
		accelLoaded = fbName && acName && OSMetaClass::getMetaClassWithName(fbName) != nullptr && OSMetaClass::getMetaClassWithName(acName) != nullptr;
		if (fbName) fbName->release();
		if (acName) acName->release();
		if (accelLoaded) break;
		IOSleep(100);
	}
	if (!accelLoaded) { fail("accelerator-kext", (unsigned)kl, 0, 0); return; }
	N48LOG("native-boot: accelerator kext classes present after %llu ms", ms());

	// 1. the DisplayPort framebuffer driver must be attached (it publishes the second display's EDID the publication compares with)
	// 850 (H1, "no HDMI dependency"): the second (HDMI) display is OPTIONAL. Whatever is connected decides:
	//   * the DisplayPort monitor's EDID from the framebuffer driver is required (as before, the pipe that is adopted is its pipe);
	//   * a second display exists when the HDMI connector's hot-plug pin is high (DC_GPIO_HPD_Y, byte 3: connector 3) AND the framebuffer
	//     driver read an EDID from it. Then the second-display stage runs and two pipes are adopted, exactly as in 849.
	//   * otherwise the second-display stage is skipped entirely and ONE pipe is adopted. The display machine's own rule already allows
	//     that (n48m6::expect_mask: "exactly the instances that have a published framebuffer, the DP always").
	if (!fb) { fail("framebuffer", 0, 0, 0); return; }      // 878: the wait (and the hot-plug word) moved up to the role check
	// (ports step 1, navi44/ports/PLAN.md) the card's route table from its VBIOS (RDNA4FB "AtomBIOS,ConnectorRoutes"), READ ONLY: per
	// connector its kind, transmitter (PHY A..F), DDC / AUX line, hot-plug pin, whether a monitor is plugged (DC_GPIO_HPD_Y) and whether the
	// framebuffer driver read its EDID. Nothing below decides with it yet: the paths are still the reference card's.
	n48ports::Table portTable{};
	{
		char routes[256], ports[400];
		ports[0] = 0;
		if (nb_framebuffer_string(pci, "AtomBIOS,ConnectorRoutes", routes, sizeof(routes))) {
			const n48ports::Table t = n48ports::parse(routes);
			portTable = t;
			for (unsigned i = 0; t.ok && i < t.count; ++i) {
				const auto &q = t.port[i];
				char key[16]; n48ports::edid_key(q, key, sizeof(key));
				const bool plug = hpdY != 0xffffffffu && n48ports::plugged(q, hpdY), edid = nb_framebuffer_ready(pci, key);
				char one[72];
				snprintf(one, sizeof(one), "%s%u:%s/PHY%c/%s/hpd%u/%s%s", i ? "," : "", i, n48ports::kind_name(q.kind), n48ports::link_letter(q.link),
				         key + 5, q.hpdPin, plug ? "plugged" : "empty", edid ? "+edid" : "");
				strlcat(ports, one, sizeof(ports));
				N48LOG("ports: connector %u %s on PHY %c (conn 0x%04x enc 0x%04x), %s, hot-plug pin %u (HPD_Y byte %u) %s, EDID %s",
				       i, n48ports::kind_name(q.kind), n48ports::link_letter(q.link), q.connObj, q.encObj, key + 5, q.hpdPin, q.hpdByte,
				       plug ? "HIGH" : "low", edid ? "read" : "none");
			}
			if (!t.ok) N48LOG("ports: route table not understood: \"%s\"", routes);
		} else N48LOG("ports: the framebuffer driver publishes no route table (RDNA4FB older than 0.0.41)");
		setProperty("Navi48,Ports", ports[0] ? ports : "unknown (no route table)");
	}
	bool hdmi = false;
	for (unsigned i = 0; i < 80 && hdmiPlug && !foreign; ++i) { if ((hdmi = nb_framebuffer_ready(pci, "EDID,DDC3"))) break; IOSleep(100); }      // 879: no HDMI stage beside a foreign display
// HDMI40-BEGIN
	if (n48dcn::hdmiEdidOn()) n48dcn::hdmiEdidBoot(this, hdmiPlug);
	if (n48dcn::hdmiEdidOn() && hdmi) {
		uint8_t base[128];
		const uint32_t length = nb_framebuffer_edid(pci, "EDID,DDC3", base, sizeof(base));
		if (length != sizeof(base) || !n48dcn::hdmiEdidMatchesBase(base)) {
			hdmi = false;
			N48LOG("HDMI EDID: acquisition/identity refused before the HDMI stage; no retry this boot");
		}
	}
// HDMI40-END
	// local patch v5: NVRAM navi48-nohdmi2=1: in macOS the HDMI display never takes the second display (the TV stays plugged in for other OSes),
	// so a DisplayPort monitor that is slow at power-on gets the slot (or the idle slot with navi48-dp2idle=1) instead.
	if (hdmi && nb_nvram_u32("navi48-nohdmi2") == 1u) { hdmi = false; N48LOG("native-boot: local patch: navi48-nohdmi2=1: the HDMI display is ignored for the second display"); }
	// 858 (C3 M-B2): no HDMI display, the switch, and the framebuffer driver read an EDID over AUX channel 2 while the 4K is on another
	// connector: the second display is the DisplayPort sink on connector 2 (instance 1, pipe 1).
	bool dp2 = false;
	// 866: the second sink may be on ANY DisplayPort connector that is not the main display's: the first one whose EDID the framebuffer driver read.
	static const char *const kAuxKey[3] = { "EDID,AUX0", "EDID,AUX1", "EDID,AUX2" };
	uint32_t dp2Conn = 2u;
	const bool dp2Allowed = nb_dp2_on() && (!foreign || foreignSecond) && !amdgpu::gPortsIrregular;
	if (amdgpu::gPortsIrregular && nb_dp2_on()) N48LOG("native-boot: a second DisplayPort display is not brought up on this board yet (its AUX lines differ from its transmitters, 0.1.90)");
	auto findDp2 = [&]() {
		for (unsigned i = 0; i < 30 && !dp2; ++i) {
			for (uint32_t k = 0; k < 3u && !dp2; ++k)
				if (strcmp(amdgpu::dp_edid_key(), kAuxKey[k]) != 0 && nb_framebuffer_ready(pci, kAuxKey[k])) { dp2 = true; dp2Conn = k; }
			if (!dp2) IOSleep(100);
		}
	};
	// 920 (HDMI stage H0, amd/n48_role_pure.h n48role::second): with an HDMI display AND a second DisplayPort sink the DisplayPort display keeps the
	// second display; the HDMI display is recorded only (NVRAM navi48-hdmi2nd=1 = the rule before 920: HDMI wins).
	bool hdmiParked = false, hdmiSearched = false;
	if (hdmi && dp2Allowed && nb_nvram_u32("navi48-hdmi2nd") != 1u) {
		findDp2(); hdmiSearched = true;
		if (n48role::second(true, dp2, false) == n48role::Second::Dp2) { hdmi = false; hdmiParked = true; }
	}
	// An HDMI display at boot and no second DisplayPort sink: not the boot HDMI stage (pipe 2 at 1920x1080@60 only, the main display held at
	// 60 Hz) but the second display's slot, idle, which the hot-plug watcher lights over its HDMI row - the display then has the rates and sizes of its
	// EDID (165 Hz) as after a hot-plug. NVRAM navi48-hdmiboot=1 = the boot HDMI stage of before.
	bool hdmiSlot = false;
	if (n48dcn::dp2HdmiOnSlot(hdmi, hdmiSearched, dp2, nb_nvram_u32("navi48-dp2idle"), dp2Allowed, foreign, nb_nvram_u32("navi48-dp2hdmi") == 1u,
	                          amdgpu::card_profile_for_device(0x7550) == &amdgpu::card(), nb_nvram_u32("navi48-hdmiboot") == 1u)) {
		hdmi = false; hdmiSlot = true;
		N48LOG("native-boot: HDMI display plugged (EDID read), no second DisplayPort display: the second display's slot comes up idle and its HDMI row lights it (NVRAM navi48-hdmiboot=1 = the boot HDMI stage)");
	}
	setProperty("Navi48,HdmiAtBoot", !hdmiPlug ? "empty" : hdmiParked ? "plugged, EDID read: recorded only, the second display is the DisplayPort one (navi48-hdmi2nd=1 = HDMI first)" :
	                                 hdmiSlot ? "plugged, EDID read: lit on the second display's slot by the watcher, with its EDID's rates and sizes (navi48-hdmiboot=1 = the boot HDMI stage)" :
	                                 hdmi ? "plugged, EDID read: the second display" : foreign ? "plugged: not used beside a foreign main display" : "plugged, no EDID");
	// (third display, stage 1) the parked HDMI display is no longer recorded only. After the second DisplayPort display is up and published,
	// the boot HDMI stage (pipe 2 / OTG2 / PHY D at the typed 1920x1080@60, display index 1) runs on top of it: three framebuffers are adopted.
	// The main display's rate round is not armed in this layout yet (no three-pipe profile): it stays at its firmware mode. RX 9070 / 9070 XT only,
	// never beside a foreign main display (hdmi is false there). NVRAM navi48-nohdmi3=1 = as before (recorded only); unplugging the HDMI monitor is the same.
	bool hdmi3 = hdmiParked && dp2 && amdgpu::card_profile_for_device(0x7550) == &amdgpu::card() && nb_nvram_u32("navi48-nohdmi3") != 1u;
	uint32_t third = 0u;      // 0 = none, 1 = lit and published, 2 = stopped after a change (pipe 2 touched, no framebuffer)
	if (hdmiParked) N48LOG("native-boot: HDMI display plugged (EDID read) and a second DisplayPort display found: the DisplayPort display keeps the second display, %s", hdmi3 ? "the HDMI display becomes the THIRD display (pipe 2, 1920x1080@60)" : "HDMI recorded only");
	if (!hdmi && dp2Allowed) findDp2();
	// hp1 (live hot-plug, stage P1; dcn/navi48_dp2_idle_pure.h): NO second display at boot and the trial switch NVRAM navi48-dp2idle=1: the second display's slot
	// comes up anyway - pipe 1 without a link, its plane, the nub published OFFLINE - so that a monitor plugged into a free DisplayPort connector later is lit and
	// adopted by the hot-plug watcher (866 / 917). Absent / 0 = as before: one display, no slot, a later monitor needs a restart.
	bool dp2Idle = false;
	// local patch v9: park the idle DP slot only when another DisplayPort connector has a monitor plugged in (hot-plug HIGH, even asleep: the
	// relink can wake it since v8). With nothing on a second DisplayPort, no slot is parked and the HDMI display (hdmic, PHY C) takes the second
	// display as before - so the TV is used in macOS only when the second monitor is unplugged, with no switch to flip.
	bool dpWaiting = false; int dpWaitingLink = -1;
	{
		const int mainLink = (int)(amdgpu::gPortSwap.on ? amdgpu::gPortSwap.port : n48port::kHome);
		for (unsigned i = 0; portTable.ok && i < portTable.count && hpdY != 0xffffffffu; ++i) {
			const auto &q = portTable.port[i];
			if (q.kind == n48ports::Kind::DP && q.link >= 0 && (int)q.link != mainLink && n48ports::plugged(q, hpdY)) { dpWaiting = true; dpWaitingLink = q.link; }
		}
		N48LOG("native-boot: local patch v9: second DisplayPort sink plugged: %s (PHY %d)", dpWaiting ? "yes - the slot waits for it" : "no - HDMI may take the second display", dpWaitingLink);
	}
	if (dpWaiting && n48dcn::dp2IdleWanted(nb_nvram_u32("navi48-dp2idle"), dp2Allowed, foreign, hdmi, dp2)) {
		const uint32_t k = n48dcn::dp2IdleConnector();
		if (k != n48dcn::kDp2NoConnector) { dp2 = true; dp2Idle = true; dp2Conn = k; }
		N48LOG("native-boot: no second display and navi48-dp2idle=1: the second display's slot comes up idle (parked on connector %u)%s", k, dp2Idle ? "" : " - REFUSED: no connector may carry a second link");
	}

	// local 3display (RX 9060 XT): NVRAM navi48-hdmi3c=1 lights the HDMI connector on PHY C (ddc 2, hpd 3) as a THIRD display on instance 2
	// (OTG2 / plane 2 with DIG2 / SYMCLKC / PLL2), next to the main DisplayPort display and the second one on the DP link. Opt-in: without the
	// switch nothing here runs. The port is taken from the route table (the stock hot-plug helper reads HPD byte 3, the RX 9070's HDMI pin).
	if (!hdmi3 && dp2 && nb_nvram_u32("navi48-hdmi3c") == 1u && amdgpu::card_profile_for_device(0x7550) != &amdgpu::card()) {
		const n48ports::Port *h = nullptr;
		for (unsigned i = 0; portTable.ok && i < portTable.count; ++i) {
			const auto &q = portTable.port[i];
			if (q.kind == n48ports::Kind::HDMI && q.link == 2 && q.hpdPin == 3u && q.ddc == 2u) h = &portTable.port[i];
		}
		const bool plug = h && hpdY != 0xffffffffu && n48ports::plugged(*h, hpdY);
		bool edid = false;
		for (unsigned i = 0; plug && i < 30 && !edid; ++i) { if ((edid = nb_framebuffer_ready(pci, "EDID,DDC2"))) break; IOSleep(100); }
		if (plug && edid) { hdmi3 = true; ::n48d2_monb_on_c = 1u; }
		N48LOG("native-boot: local 3display: HDMI on PHY C as the third display: %s", !h ? "no HDMI port on PHY C in the route table" : !plug ? "the connector is empty" : !edid ? "plugged, no EDID over DDC2" : "yes (instance 2 on PHY C)");
	}
	// (ports step 3a, navi44/ports/PLAN.md) an HDMI monitor on the connector that is the upstream "monitor A" route - HDMI on UNIPHY C,
	// DDC line 2, hot-plug pin 3 (the RX 9060 XT's third connector) - is driven as the second display through instance 1 (OTG1 / DIG2 / PHY C),
	// whose firmware command templates (3 / 5 / 7) and display ops exist unchanged. Only with the tester switch NVRAM navi48-hdmic=1, only when no
	// other second display was chosen, never when the main display is on that link; 1920x1080@60 (the instance's typed timing).
	bool hdmic = false;
	// Option 4, stage 5: decided ONCE, right after the second link is up and BEFORE its framebuffer is published: the aux framebuffer reads its
	// mode list when it attaches, and the 120 / 144 / 160 Hz rows exist only while the view is on (first hardware boot, 9 Dec 2026: decided
	// after the publish, the view was on but macOS listed 60 Hz only).
	bool second4k = false, decided4k = false;
	uint32_t max4k = 0u;
	auto decide4k = [&]() {
		decided4k = true;
		n48e2r::BootFacts f {};
		f.route = nb_switch_on("navi48-4k2");      // on unless set to 0: the facts below decide
		f.foreign = foreign; f.mainHdmi = mainHdmi; f.portSwap = amdgpu::gPortSwap.on != 0u; f.irregular = amdgpu::gPortsIrregular != 0u;
		f.second = dp2; f.secondIdle = dp2Idle; f.secondHdmi = hdmi || hdmic || hdmiSlot; f.third = third != 0u || hdmi3; f.rates = nb_rates_on() && gS3LightLevel != 6u;
		f.secondConnector = dp2Conn;
		if (f.route && dp2 && !dp2Idle && pci) {
			uint8_t *e2 = (uint8_t *)IOMalloc(256);
			if (e2) {
				n48role::Info inf {};
				const uint32_t el = nb_framebuffer_edid(pci, kAuxKey[dp2Conn < 3u ? dp2Conn : 2u], e2, 256u);
				f.secondQualified = n48role::classify(e2, el, inf) == n48role::Main::Typed;
				max4k = n48e2r::max_hz(e2, el);      // this monitor's own top rate: the rows above it are not listed
				IOFree(e2, 256);
			}
			uint32_t bi[6] = { 0, 0, 0, 0, 0, 0 };
			n48dcn::dp2BaseInfo(bi);
			f.secondW = bi[0]; f.secondH = bi[1]; f.secondKhz = bi[2];
		}
		const n48e2r::Boot b4k = n48e2r::boot(f);
		uint32_t vrc = 0u;
		if (b4k == n48e2r::Boot::On) { n48dcn::dp2EngineSetMaxHz(max4k); vrc = n48dcn::dp2EngineViewBoot(dp2Conn); second4k = vrc == 0u; }
		char s4[200];
		if (b4k == n48e2r::Boot::On && !second4k) snprintf(s4, sizeof(s4), "off: the engine's view could not be set up (rc %u)", vrc);
		else if (second4k) snprintf(s4, sizeof(s4), "on: the 4K on the second display's connector lists the engine's rates up to its own top rate, %u Hz (120 / 144 / 160 Hz, the DSC pair engine on pipes 1 + 3)", max4k);
		else snprintf(s4, sizeof(s4), "%s", n48e2r::boot_name(b4k));
		setProperty("Navi48,Second4K", s4);
		if (f.route || second4k) N48LOG("native-boot: 4K as the second display (navi48-4k2): %s (second connector %u, EDID qualified %u, top rate %u Hz, timing %ux%u %u kHz)", s4, dp2Conn, f.secondQualified, max4k, f.secondW, f.secondH, f.secondKhz);
	};
	{
		// ON by default on the RX 9060 XT desktop step (tester report 28 Nov: the HDMI monitor on PHY C stayed dark); NVRAM navi48-nohdmic=1 turns it off
		const bool want = nb_nvram_u32("navi48-hdmic") == 1u || (amdgpu::tester_desktop() && nb_nvram_u32("navi48-nohdmic") != 1u);
		const n48ports::Port *c = nullptr;
		for (unsigned i = 0; portTable.ok && i < portTable.count; ++i) {
			const auto &q = portTable.port[i];
			if (q.kind == n48ports::Kind::HDMI && q.link == 2 && q.hpdPin == 3u && q.ddc == 2u) c = &portTable.port[i];
		}
		const bool plug = c && hpdY != 0xffffffffu && n48ports::plugged(*c, hpdY);
		const bool mainOnC = (amdgpu::gPortSwap.on ? amdgpu::gPortSwap.port : n48port::kHome) == 2u;      // By transmitter, not by the EDID key (the AUX line)
		bool edid = false;
		if (want && c && plug && !hdmi && !dp2 && !mainOnC)
			for (unsigned i = 0; i < 30 && !edid; ++i) { if ((edid = nb_framebuffer_ready(pci, "EDID,DDC2"))) break; IOSleep(100); }
		hdmic = want && c && plug && edid && !hdmi && !dp2 && !mainOnC;
		const char *hdmicWhy = !c ? "no HDMI connector on PHY C / ddc 2 / hpd 3 in the route table" : !plug ? "the connector is empty" :
		                  mainOnC ? "the main display is on that link" : (hdmi || dp2) ? "another second display was chosen" :
		                  !want ? "off (NVRAM navi48-hdmic=1 turns it on; on by default with the RX 9060 XT desktop step unless navi48-nohdmic=1)" : !edid ? "plugged, but no EDID read over DDC2" : "the second display";
		setProperty("Navi48,HdmiC", hdmicWhy);
		if (c) N48LOG("native-boot: HDMI on PHY C (ddc 2, hpd 3): %s", hdmicWhy);
	}
	setProperty("Navi48,SecondSlot", dp2Idle ? "idle at boot: no display; published offline, lit at the first hot-plug (navi48-dp2idle=1)" : dp2 ? "a display at boot" : "none");
	if (dp2) {      // 873 / 874 (S3c step 3): the base-timing switch (NVRAM navi48-dp2base = a CTA video code, e.g. 4 = 1280x720@60; 254 = the typed 1080p60 bring-up; absent / 0 = the EDID's preferred timing)
		const uint32_t vic = foreign ? n48role::kForeignSecondBase : nb_nvram_u32("navi48-dp2base");      // 879: beside a foreign display only the typed 1080p60 bring-up
		n48dcn::dp2SetBaseVic(vic);
		n48dcn::dp2SetBaseOnly(foreign);
		setProperty("Navi48,NativeBootSecondBase", (uint64_t)vic, 32);
		if (vic) N48LOG("native-boot: the second display's base timing is FORCED to CTA video code %u (NVRAM navi48-dp2base) when its EDID lists it", vic);
	}
	// 884: list the second display's drawing sizes (HiDPI steps) with the trial switch NVRAM navi48-dp2hidpi=1; decided before the nub is published (the aux kext asks the list once)
	if (dp2) n48dcn::dp2SetDrawSizes(nb_switch_on("navi48-dp2hidpi"));      // on unless set to 0 (a trial switch until 10 Dec 2026)
	// And its SMALLER drawing sizes (1600x900, 1280x720 on a 1080p plane; the Metal bundle 247 scales them up). Built in; NVRAM navi48-dp2nodown=1 = off.
	if (dp2 || hdmic) { const bool down = nb_nvram_u32("navi48-dp2nodown") != 1u; n48dcn::dp2SetDownSizes(down); setProperty("Navi48,SecondDownSizes", down ? "on" : "off (NVRAM navi48-dp2nodown=1)"); }      // Also the HDMI monitor on PHY C
	// 917 (live swap, stage L2): the off switch of "macOS follows the display on the second link" (bit 0: never report offline; bit 1: no table change). Absent = everything on,
	// and nothing of it runs without an aux framebuffer that watches (aux >= 0.0.13).
	if (dp2) n48dcn::dp2SetLiveOff(nb_nvram_u32("navi48-dp2liveoff"));
	// The second display's hardware cursor (the aux framebuffer offers it only with its own switch); NVRAM navi48-nod2cur=1 = off
	if (dp2) n48dcn::dp2CursorSetOff(nb_nvram_u32("navi48-nod2cur") == 1u); n48dcn::cursorCmSetOff(nb_nvram_u32("navi48-nocmfix") == 1u);
	// 919 (resolution change): the second display's table also lists its timings of other sizes that fit the plane (trial switch; off = the table of 918)
	if (dp2) n48dcn::dp2SetSizes(nb_nvram_u32("navi48-dp2sizes") == 1u);
	// hp2 (live hot-plug, stage P3 / H1): the slot's HDMI row (an HDMI monitor plugged while the slot has no DisplayPort link is driven from pipe 1). Absent / 0 = off.
	{	// The pre-OS firmware ring is carried over its end before a second-display transaction that would not fit (128 commands a boot
		// before: the 25th HDMI resolution change of a boot left the display dark). Built in; NVRAM navi48-noringcarry=1 = off (refusal instead).
		const bool off = nb_nvram_u32("navi48-noringcarry") == 1u;
		n48dcn::dp2SetRingCarryOff(off);
		// A size change of the second display marks its scan-out instance as taken back BEFORE the restore of the console buffer begins, so the Metal
		// bundle never reads the restore as a lost plane (it switched the display off for the session: an HDMI display with backlight only). NVRAM navi48-norevokemark=1 = as before.
		const bool rlate = nb_nvram_u32("navi48-norevokemark") == 1u;
		n48dcn::scanXSetRevokeLate(rlate);
		// (diagnostic) the wide quarantine of given-back system memory (n48_quar_pure.h). NVRAM navi48-quarnarrow=1 = 0.1.124's.
		const bool qnarrow = nb_nvram_u32("navi48-quarnarrow") == 1u;
		amdgpu::n1c_set_quar_narrow(qnarrow);
		setProperty("Navi48,Quarantine", qnarrow ? "narrow (NVRAM navi48-quarnarrow=1): applications only, 5 s, 512 MiB, as 0.1.124" : "wide: applications and WindowServer, 15 s, 3 GiB / 4096 buffers, canary up to 32 MiB");
		setProperty("Navi48,RevokeMark", rlate ? "late (NVRAM navi48-norevokemark=1): marked after the restore, as before 0.1.124" : "early: a size change is marked as taken back before its restore begins");
		setProperty("Navi48,RingCarry", off ? "off (NVRAM navi48-noringcarry=1): a transaction that does not fit the firmware ring is refused" : "on: the firmware ring is carried over its end before a transaction that would not fit");
	}
	if (dp2) n48dcn::dp2SetHdmiAllowed(nb_nvram_u32("navi48-dp2hdmi") == 1u && !hdmi3);      // The slot's HDMI row and the third display share PHY D / DIG3 / PLL3
	if (dp2) n48dcn::dp2SetHdmiBootRelease(hdmiSlot);
	// HDMI 4K60 on the slot's HDMI row (RX 9070 / 9070 XT, with the HDMI row): its table lists the monitor's other sizes and the idle slot's
	// plane gets 4K buffers. Built in; NVRAM navi48-nohdmisizes=1 = off (the HDMI row of 0.1.104: the plane's own size only).
	if (dp2) {
		const bool n48 = amdgpu::card_profile_for_device(0x7550) == &amdgpu::card();
		const bool on = n48 && nb_nvram_u32("navi48-dp2hdmi") == 1u && nb_nvram_u32("navi48-nohdmisizes") != 1u;
		n48dcn::dp2SetHdmiSizes(on);
		setProperty("Navi48,HdmiSizes", !n48 ? "not this card" : on ? "on: the HDMI row lists other sizes (4K60), idle slot with 4K buffers" : "off");
	}
	if (dp2 && !n48dcn::dp2SetConnector(dp2Conn)) { N48LOG("native-boot: connector %u cannot carry the second DisplayPort link (the main display's, or a link exists already)", dp2Conn); dp2 = false; }
	if (dp2) setProperty("Navi48,NativeBootSecondConnector", (uint64_t)dp2Conn, 32);
	uint64_t displays = (hdmi || dp2 || hdmic) ? 2u : 1u;   // Not const (the HDMI-C fallback below)
	setProperty("Navi48,NativeBootDisplays", displays, 32);
	setProperty("Navi48,NativeBootSecond", hdmi ? "hdmi" : dp2 ? "dp2" : hdmic ? "hdmic" : "none");
	N48LOG("native-boot: hot-plug pins %#x: HDMI connector %s, HDMI EDID %s -> %llu display(s)", hpdY, hdmiPlug ? "plugged" : "empty", hdmi ? "read" : "none", (unsigned long long)displays);

	// 2. the second display from scratch + its publication: the verbs and arguments of the service's HDMI stage, in its order
	struct NbStep { uint32_t action; uint64_t arg; const char *name; };
	static const NbStep seq[] = {
		{ 95, 0x8314c5054ull, "pclk-otg2-on" }, { 98, 0x201, "disp2-timing" }, { 95, 0xa314c5054ull, "phyd-enable" }, { 95, 0xc314c5054ull, "digd-setup" },
		{ 98, 0x202, "disp2-connect" }, { 98, 0x208, "disp2-plane" }, { 98, 0x209, "disp2-show" }, { 98, 0x20b, "disp2-crc" }, { 98, 0x20e, "disp2-fbhold" },
		{ 105, 0x2, "fbpublish" } };
	// The same stage for the HDMI monitor on PHY C (instance 1, templates 3 / 5 / 7 = pclk-otg1-on, phyc-enable-dvi, digc-setup-dvi)
	// local 3display: the third display's stage on PHY C (templates 16 / 17 / 18 = pclk-otg2c-on, phyc2-enable-dvi, digc2-setup-dvi; verbs as `seq`)
	static const NbStep seq3c[] = {
		{ 95, 0x10314c5054ull, "pclk-otg2c-on" }, { 98, 0x201, "disp2-timing" }, { 95, 0x11314c5054ull, "phyc2-enable" }, { 95, 0x12314c5054ull, "digc2-setup" },
		{ 98, 0x202, "disp2-connect" }, { 98, 0x208, "disp2-plane" }, { 98, 0x209, "disp2-show" }, { 98, 0x20b, "disp2-crc" }, { 98, 0x20e, "disp2-fbhold" },
		{ 105, 0x2, "fbpublish" } };
	static const NbStep seqC[] = {
		{ 95, 0x3314c5054ull, "pclk-otg1-on" }, { 98, 0x101, "disp2c-timing" }, { 95, 0x5314c5054ull, "phyc-enable" }, { 95, 0x7314c5054ull, "digc-setup" },
		{ 98, 0x102, "disp2c-connect" }, { 98, 0x108, "disp2c-plane" }, { 98, 0x109, "disp2c-show" }, { 98, 0x10b, "disp2c-crc" }, { 98, 0x10e, "disp2c-fbhold" },
		{ 105, 0x1, "fbpublish-c" } };
	uint64_t x[kAccelExtraScalars] = {};
	// 846: the result word of the firmware-command verb (95) and of disp2 (98) PACKS the status into its low 8 bits next to other
	// fields (n48dm_send_pack: status | sent << 8 | vars << 9 | polls << 32; n48d2_pack: status | op << 8 | done << 16 | ...).
	// 845 compared the whole word with 0 and so took a successful command (0x43700000300: status 0, sent, 1079 polls) for a refusal.
	auto verb_ok = [&](uint32_t action) {
		if (action == 95) return (x[0] & 0xffull) == 0 && ((x[0] >> 8) & 1ull) == 1;     // OK and really sent
		if (action == 98) return (x[0] & 0xffull) == 0;
		return x[0] == 0;                                                               // fbpublish: plain status
	};
	// review 0.1.20: the cold light's step under test (the DAL start and the stop after it) exists only on the second-DisplayPort path.
	// On any other path (an HDMI second display, no second display, the dp2 switch off) nothing is changed and nothing is published.
	if (gS3LightLevel != 0u && (hdmi || !dp2)) {
		setProperty("Navi48,ColdLightStop", "not run: the cold light needs the second-DisplayPort path (navi48-dp2boot=1 with a second DisplayPort sink, or navi48-dp2idle=1); nothing was changed");
		setProperty("Navi48,NativeBootNote", "skipped:coldlight-no-dp2-path");
		setProperty("Navi48,NativeBoot", "failed:coldlight-no-dp2-path");
		N48LOG("coldlight: NOT run (second display: %s): stopped before any change", hdmi ? "hdmi" : "none");
		return;
	}
	// The HDMI monitor on PHY C is optional. Its three status pages are read first (reads only); a refusal there means nothing
	// was changed, so the boot goes on with ONE display instead of stopping (a stopped native boot leaves the tester without the
	// accelerator: no Metal, no hardware video - RX 9060 XT reports of 28 Nov).
	if (hdmic) {
		static const uint64_t pagesC[3] = { 0x104ull, 0x105ull, 0x106ull };
		for (uint64_t page : pagesC) {
			const IOReturn kr = accelExperiment(98, nullptr, nullptr, nullptr, x, page);
			if (kr != kIOReturnSuccess || !verb_ok(98)) {
				N48LOG("native-boot: HDMI on PHY C: status page %#llx refused (%#x %#llx), nothing changed: the boot goes on with ONE display", (unsigned long long)page, (unsigned)kr, (unsigned long long)x[0]);
				hdmic = false; displays = 1u;
				setProperty("Navi48,NativeBootDisplays", displays, 32);
				setProperty("Navi48,NativeBootSecond", "none");
				setProperty("Navi48,HdmiC", "refused at its status read: the boot went on with one display");
				break;
			}
		}
	}
	if (hdmi || hdmic) {   // 850: steps 2 and 3 exist only with a second display (0.1.66: or the HDMI monitor on PHY C, instance 1)
	// the service reads the second display's three status pages first (reads only); a refusal here changes nothing
	static const uint64_t statusPages[3] = { 0x204ull, 0x205ull, 0x206ull };
	static const uint64_t statusPagesC[3] = { 0x104ull, 0x105ull, 0x106ull };
	for (uint64_t page : (hdmic ? statusPagesC : statusPages)) {
		const IOReturn kr = accelExperiment(98, nullptr, nullptr, nullptr, x, page);
		if (kr != kIOReturnSuccess || !verb_ok(98)) { fail(hdmic ? "disp2c-status" : "disp2-status", 98, (unsigned long long)kr, x[0]); return; }
	}
	// (tester report of : the monitor on PHY C is a 3840x2400 panel and had 1920x1080 only) the adopted display also lists the monitor's
	// OWN sizes. Decided here, before `disp2c-plane` allocates the plane's two buffers: with the rates switch they are sized for 3840 x 2400, the bring-up
	// stays the typed 1920x1080@60. NVRAM navi48-nohdmisizes=1 = off (0.1.117's table).
	if (hdmic) {
		const bool rates = nb_nvram_u32("navi48-n44hdmirates") == n48hdmic::kSwitchOn, off = nb_nvram_u32("navi48-nohdmisizes") == 1u;
		(void)n48dcn::bind(this);
		const bool big = n48dcn::hdmicBigPlane(rates && !off);
		setProperty("Navi48,HdmiCSizes", !rates ? "off (the rates switch NVRAM navi48-n44hdmirates=1 is off)" : off ? "off (NVRAM navi48-nohdmisizes=1)" :
		            big ? "on: buffers for 3840x2400, the monitor's other sizes are listed" : "off: the plane's geometry could not take larger buffers");
	}
	const size_t nSeq = hdmic ? sizeof(seqC) / sizeof(seqC[0]) : sizeof(seq) / sizeof(seq[0]);
	for (size_t i = 0; i < nSeq; ++i) {
		const auto &s = hdmic ? seqC[i] : seq[i];
		// the first verb (a firmware command) refuses before writing when its own gates are closed: then nothing has changed yet
		const bool first = i == 0;
		if (!first) mutated = true;
		if (hdmic && s.action == 105) {      // Before the nub exists (the aux asks its table once): the HDMI row may adopt the display (rates)
			if (nb_nvram_u32("navi48-n44hdmirates") == n48hdmic::kSwitchOn) {
				(void)n48dcn::bind(this);
				const uint32_t w = n48dcn::hdmicAdopt();
				setProperty("Navi48,HdmiCRates", n48hdmic::why_name(w));
				N48LOG("native-boot: HDMI on PHY C, rates (NVRAM navi48-n44hdmirates=1): %s (%u)", n48hdmic::why_name(w), w);
			} else setProperty("Navi48,HdmiCRates", n48hdmic::why_name(n48hdmic::kOff));
		}
		const IOReturn kr = accelExperiment(s.action, nullptr, nullptr, nullptr, x, s.arg);
		const bool ok = kr == kIOReturnSuccess && verb_ok(s.action);
		if (first && (ok || ((x[0] >> 8) & 1ull))) mutated = true;                       // sent = something changed, whatever the status
		if (!ok) { fail(s.name, s.action, (unsigned long long)kr, x[0]); return; }
		IOSleep(100);                                                                   // the service's steps are separate processes, ~0.3 s apart
	}
	N48LOG("native-boot: second display prepared and published after %llu ms", ms());

	// 3. the accelerator kext must have attached its framebuffer to the display nub (it is loaded and matching works)
	IOService *dnub = Navi48DisplayNub::published();
	bool dclient = false;
	for (unsigned i = 0; i < 80 && dnub; ++i) { if ((dclient = dnub->getClient() != nullptr)) break; IOSleep(100); }
	if (!dclient) { fail("display-nub-client", dnub != nullptr, 0, 0); return; }
	} else if (dp2) {
		// 858 (C3 M-B2): the second display over DisplayPort. The DAL firmware first (the link engine was proven with it; nothing has changed
		// before the load is accepted), then the link with OTG1's timing (n48dcn::dp2 `up`), the plane and its hold through verb 98 as for
		// HDMI (instance 1), and the publication of display index 2 (its EDID comes from the framebuffer driver's AUX read).
		(void)n48dcn::bind(this);   // the display layer (verb 98 binds it itself; the link engine is called directly)
		Navi48DmubPspReport d2r {};
		if (!navi48_dmub_psp_load(1u, NAVI48_DMUB_PSP_LOAD_MAGIC, &d2r) || d2r.rc != 0u) { fail("dp2-firmware-load", d2r.stage, d2r.rc, 0); return; }
		mutated = true;
		if (gS3LightLevel != 0u) n48_coldlight_before_dal(this);   // The census right before the start (what the ladder and the PSP load changed is before it)
		Navi48DmubBootReport d3r {};
		if (!navi48_dmub_boot(1u, NAVI48_DMUB_BOOT_MAGIC, &d3r) || d3r.rc != 0u) {
			if (gS3LightLevel != 0u) n48_coldlight_after_dal(this, d3r.rc, d3r.stage);   // The census column and the DMCUB samples also when the start failed
			fail("dp2-firmware-start", d3r.stage, d3r.rc, 0); return;
		}
		N48LOG("native-boot: DAL firmware loaded and started after %llu ms", ms());
		if (gRoleSwapTo < n48port::kDpConnectors) {      // Role swap: the display clock floor, the firmware's display off, the 4K on pipe 0, then the boot goes on
			// The firmware left 163.6 MHz for the 1080p; the 4K needs the 600 MHz it leaves when it lights the 4K itself. NOT the foreign
			// clock floor: that one keeps the HDMI lease / DP memory owner for the boot and pins DCF at 750, and the 160 Hz round needs both free.
			static char fc[600]; fc[0] = 0;
			const uint32_t frc = n48dcn::roleSwapClocks(fc, sizeof(fc));
			setProperty("Navi48,RoleSwapClocks", fc[0] ? fc : "not run");
			N48LOG("roleswap: display clocks to 600 MHz rc %u after %llu ms: %s", frc, ms(), fc);
			if (frc != 0u) {
				setProperty("Navi48,RoleSwap", "the display clocks were not raised: the 4K was not lit, nothing of the displays changed");
				fail("roleswap-clock", frc, gRoleSwapFrom, gRoleSwapTo); return;
			}
			static char rnote[600];
			const uint32_t rrc = n48dcn::roleSwapLight(gRoleSwapFrom, gRoleSwapTo, rnote, sizeof(rnote));
			char rs[640];
			snprintf(rs, sizeof(rs), "stage 2 %s after %llu ms (rc %u): %s", rrc == 0u ? "lit, the activation goes on" : "STOPPED", ms(), rrc, rnote);
			setProperty("Navi48,RoleSwap", rs);
			N48LOG("roleswap: %s", rs);
			if (rrc != 0u) { fail("roleswap-light", rrc, gRoleSwapFrom, gRoleSwapTo); return; }
			n48dcn::roleSwapRoundPrep();
			const uint32_t g = n48dcn::coldLightGoldenRetake();
			N48LOG("roleswap: pipe 0 re-created, golden copies again (%u): continuing into the native activation (second display on connector %u)", g, gRoleSwapFrom);
		}
		if (gRoleSwapTo >= n48port::kDpConnectors && foreign && !mainHdmi && dp2 && !third && !hdmic && n48dcn::dp4kLevel() >= 1u && pci && amdgpu::card_profile_for_device(0x7550) == &amdgpu::card()) {
			uint8_t *ped = (uint8_t *)IOMalloc(1024);
			if (ped) {
				uint32_t pn = nb_framebuffer_edid(pci, amdgpu::dp_edid_key(), ped, 1024u);
				if (pn >= 128u && ped[126] != 0u) {
					char fk[48]; snprintf(fk, sizeof(fk), "%s-Full", amdgpu::dp_edid_key());
					uint8_t *full = (uint8_t *)IOMalloc(1024);
					if (full) {
						uint32_t fn = 0;
						for (unsigned i = 0; i < 10 && (fn = nb_framebuffer_edid(pci, fk, full, 1024u)) < 256u; ++i) IOSleep(100);
						if (fn >= 256u && (fn % 128u) == 0u && memcmp(full, ped, 128) == 0) { memcpy(ped, full, fn); pn = fn; }
						IOFree(full, 1024);
					}
				}
				const bool consoleResized = nb_framebuffer_ready(pci, "RDNA4,ConsoleResized");
				if (n48dcn::dp4kNeedsPromote(ped, pn)) {
					const bool gateOk = n48dp4k::promote_gate_ok(consoleResized, bootFbOff, vramBase) && refreshResizedConsole();
					if (!gateOk) {
						char snote[180];
						snprintf(snote, sizeof(snote), "skipped (dp2): consoleResized=%u bootFbOff=0x%llx vramBase=0x%llx (keeping firmware raster)",
						         (unsigned)consoleResized, (unsigned long long)bootFbOff, (unsigned long long)vramBase);
						setProperty("Navi48,Dp4kPromote", snote);
						N48LOG("native-boot: dp4k boot promote %s", snote);
					} else {
						static char pnote[520]; pnote[0] = 0;
						const uint32_t prc = n48dcn::dp4kBootPromote(ped, pn, pnote, sizeof(pnote));
						setProperty("Navi48,Dp4kPromote", pnote[0] ? pnote : "failed");
						N48LOG("native-boot: dp4k boot promote (dp2) rc %u after %llu ms: %s", prc, ms(), pnote);
						if (prc != 0u) { IOFree(ped, 1024); fail("dp4k-promote", prc, 0, 0); return; }
						mutated = true;
					}
				}
				IOFree(ped, 1024);
			}
		}
		if (gS3LightLevel != 0u) {      // 0.1.20, the late start with the cold light only
			n48_coldlight_after_dal(this, 0u, d3r.stage);
			if (gS3LightLevel <= 1u) {
				setProperty("Navi48,ColdLightStop", "level 1: stopped after the DAL firmware start, as requested (after the ladder, the display code wrote only what the DMUB boot op writes: the DMCUB block, its reset release and our own VRAM block)");
				N48LOG("coldlight: STOPPED at level 1 as requested: the DAL firmware start was the step under test");
				fail("coldlight-level-1", 1u, 0, 0); return;
			}
			// 0.1.21, level 2: can we talk to the monitors on this DCN? (pads to AUX mode, AUX_CONTROL as the firmware had it, DPCD + EDID)
			n48_coldlight_aux(this);
			if (gS3LightLevel <= 2u) {
				setProperty("Navi48,ColdLightStop", "level 2: stopped after the AUX proof, as requested");
				N48LOG("coldlight: STOPPED at level 2 as requested: the AUX proof was the step under test");
				fail("coldlight-level-2", 2u, 0, 0); return;
			}
			// 0.1.24, levels 3..5: pipe 0 raster / the main link / the plane, lit by us (dcn/navi48_coldlight.inc). Always a stop:
			// the activation on top of the re-created state is the next increment.
			{
				static char note[420];      // single flight: the late start runs once
				const uint32_t crc = n48dcn::coldLightRun(gS3LightLevel, note, sizeof note);
				setProperty("Navi48,ColdLightPipe", note);
				setProperty("Navi48,ColdLightStop", crc ? "levels 3..5: the cold light stopped with an error (Navi48,ColdLightPipe)" : "levels 3..5: stopped after the requested level, as planned");
				if (crc != 0u || gS3LightLevel <= 5u) {
					N48LOG("coldlight: STOPPED after level %u (result %u)", gS3LightLevel, crc);
					fail("coldlight-level-3-5", gS3LightLevel, crc, 0); return;
				}
				// 0.1.24, levels 6 / 7: pipe 0 is the firmware's pipe again: the native activation below runs UNCHANGED on top of it
				// (second DisplayPort link, plane, publication, Metal nub, adoption). Level 6 keeps the boot-rate round off (60 Hz),
				// level 7 lets it take the main display to 160 Hz as at a cold boot.
				const uint32_t g = n48dcn::coldLightGoldenRetake();
				setProperty("Navi48,ColdLightStop", gS3LightLevel == 6u ? "level 6: the cold light lit pipe 0; the native activation continues on top of it, boot rates off"
				                                                         : "level 7: the cold light lit pipe 0; the native activation and the boot-rate round continue on top of it");
				N48LOG("coldlight: level %u: pipe 0 re-created, golden copies again (%u): continuing into the native activation%s", gS3LightLevel, g, gS3LightLevel == 6u ? " with the boot-rate round OFF" : " and the boot-rate round");
			}
		}
		// 882 (route J stage 2b): beside a foreign main display the clock floor comes BEFORE the second link (881 ran it after: T3, 12 Nov, held at
		// 750 MHz), so that the second display can come up at ITS preferred timing - with the trial switch NVRAM navi48-foreign-pref=1 and only
		// when the floor is really held. Otherwise the typed 1080p60 base of 879 stays. One mode either way.
		if (foreign && nb_switch_on("navi48-foreign-clk")) {      // on unless set to 0 (a trial switch until 10 Dec 2026)
			char fc[224];
			const uint32_t frc = n48dcn::foreignClockRun(false, fc, sizeof(fc));
			setProperty("Navi48,ForeignClock", fc[0] ? fc : "not run");
			N48LOG("native-boot: foreign clock floor (before the second link) rc %u after %llu ms: %s", frc, ms(), fc);
			if (frc == 0u && nb_switch_on("navi48-foreign-pref")) {
				n48dcn::dp2SetBaseVic(0u);
				setProperty("Navi48,NativeBootSecondBase", (uint64_t)0u, 32);
				setProperty("Navi48,NativeBootMain", "foreign + second (preferred timing)");
				N48LOG("native-boot: the clock floor is held: the second display comes up at its EDID preferred timing");
			}
		}
		{   // local patch v13: hand the framebuffer driver's EDID of the second sink to the link code (its own read races the sink waking up)
			uint8_t se[256]; uint32_t sl = 0;
			if (!dp2Idle && pci) sl = nb_framebuffer_edid(pci, kAuxKey[dp2Conn < 3u ? dp2Conn : 2u], se, 256u);
			n48dcn::dp2SeedEdid(sl >= 128u ? se : nullptr, sl);
			N48LOG("native-boot: local patch v13: framebuffer EDID of the second sink: %u byte(s)", sl);
			uint32_t cl = 0;      // local patch v17: the last EDID DP2 showed awake
			if (!dp2Idle) if (IORegistryEntry *o = IORegistryEntry::fromPath("/options", gIODTPlane)) {
				if (OSData *cd = OSDynamicCast(OSData, o->getProperty("navi48-dp2edid"))) { cl = cd->getLength(); n48dcn::dp2CacheEdid((const uint8_t *)cd->getBytesNoCopy(), cl); }
				o->release();
			}
			N48LOG("native-boot: local patch v17: cached EDID of the second connector (NVRAM navi48-dp2edid): %u byte(s)", cl);
		}
		Navi48Dp2Report *lr = IONew(Navi48Dp2Report, 1);
		if (!lr) { fail("dp2-link", 0, 0, 0); return; }
		// hp1: the idle slot has no link to train (op UPIDLE); with a display it is `up`, as before
		const uint32_t lbad = dp2Idle ? n48dcn::dp2(N48DP2_OP_UPIDLE, N48DP2_MAGIC, lr, bringupContext()) : n48dcn::dp2(N48DP2_OP_UP, N48DP2_MAGIC, lr, bringupContext());
		{   // 873 (S3c step 3): what `up` decided about the base timing, readable without the driver log: "<w>x<h> <kHz> kHz, source <0..3>, verdict <BaseWhy>, <n> model fields"
			uint32_t bi[6] = { 0, 0, 0, 0, 0, 0 }; char bs[96];
			n48dcn::dp2BaseInfo(bi);
			snprintf(bs, sizeof bs, "%ux%u %u kHz, source %u, verdict %u, %u model fields", bi[0], bi[1], bi[2], bi[3], bi[4], bi[5]);
			setProperty("Navi48,NativeBootSecondGeometry", bs);
		}
		uint32_t lrc = lr->rc, lstage = lr->stage, lreason = lr->reason;
		uint32_t lbadv = lbad;
		// local patch v5: a DisplayPort sink that is not ready at power-on no longer costs the whole native boot. With navi48-dp2idle=1 the slot
		// comes up idle instead (op UPIDLE, as when no sink is found) and the hot-plug watcher relinks the monitor once it answers.
		if ((lbadv || lrc != 0u) && !dp2Idle && nb_nvram_u32("navi48-dp2idle") == 1u) {
			N48LOG("native-boot: local patch: second DisplayPort link failed (stage %u rc %u reason %u): falling back to the idle slot; the hot-plug watcher relinks it", lstage, lrc, lreason);
			memset(lr, 0, sizeof(*lr));
			(void)n48dcn::dp2(N48DP2_OP_DOWN, N48DP2_MAGIC, lr, bringupContext());      // v8: a failed training leaves the link half up; UPIDLE wants it idle
			N48LOG("native-boot: local patch: link down before the idle slot -> rc %u stage %u reason %u", lr->rc, lr->stage, lr->reason);
			memset(lr, 0, sizeof(*lr));
			lbadv = n48dcn::dp2(N48DP2_OP_UPIDLE, N48DP2_MAGIC, lr, bringupContext());
			lrc = lr->rc; lstage = lr->stage; lreason = lr->reason;
			if (!lbadv && lrc == 0u) { dp2Idle = true; setProperty("Navi48,SecondSlot", "idle after a failed link at boot: lit at the first relink (local patch v5)"); }
			N48LOG("native-boot: local patch: idle slot fallback -> rc %u stage %u reason %u", lrc, lstage, lreason);
		}
		IODelete(lr, Navi48Dp2Report, 1);
		if (lbadv || lrc != 0u) { fail("dp2-link", lstage, lrc, lreason); return; }
		N48LOG("native-boot: second DisplayPort link up after %llu ms", ms());
		decide4k();
		static const struct { uint32_t action; uint64_t arg; const char *name; } seq2[] = {
			{ 98, 0x108, "dp2-plane" }, { 98, 0x109, "dp2-show" }, { 98, 0x10b, "dp2-crc" }, { 98, 0x10e, "dp2-fbhold" }, { 105, 0x1, "dp2-fbpublish" } };
		for (const auto &s : seq2) {
			const IOReturn kr = accelExperiment(s.action, nullptr, nullptr, nullptr, x, s.arg);
			if (kr != kIOReturnSuccess || !verb_ok(s.action)) {
				// 878: the register and value the verb stopped at (v[3]: precheck / gate register, its value) - "failed:dp2-show" alone did not say which gate (12 Nov)
				char det[128];
				snprintf(det, sizeof(det), "%s: v0=%#llx v1=%#llx v2=%#llx v3=%#llx", s.name, (unsigned long long)x[0], (unsigned long long)x[1], (unsigned long long)x[2], (unsigned long long)x[3]);
				setProperty("Navi48,NativeBootDetail", det);
				N48LOG("native-boot: %s", det);
				fail(s.name, s.action, (unsigned long long)kr, x[0]); return;
			}
			IOSleep(100);
		}
		N48LOG("native-boot: second DisplayPort display prepared and published after %llu ms", ms());
		IOService *dnub = Navi48DisplayNub::published();
		bool dclient = false;
		for (unsigned i = 0; i < 80 && dnub; ++i) { if ((dclient = dnub->getClient() != nullptr)) break; IOSleep(100); }
		if (!dclient) { fail("display-nub-client", dnub != nullptr, 0, 0); return; }
		// (third display, stage 1) the boot HDMI stage on top of the live second DisplayPort display. Its status pages are reads and its first
		// verb refuses before writing: a refusal there leaves two displays, unchanged. A stop after a change leaves pipe 2 without a framebuffer (two
		// displays adopted, the main rate round not armed). Once the nub exists there is no way back this boot: its framebuffer must attach.
		if (hdmi3 && dp2) {
			// local patch (m6-routing D): bring the displays online in PORT order. WindowServer gives the second display to come online the first spare
			// display pipe. A dozing MSI on DP2 trains at boot, drops its link once on waking and relinks a few seconds later; publishing the HDMI display
			// in that gap made the TV the second display online, so WindowServer paired it with DP2's pipe and DP2 with the TV's (the constant crossing that
			// navi48-m6swap / the size rule compensated). Wait until the DP2 link has been live for 1.5 s without a break (10 s at most; a monitor that is
			// off just costs the wait, and the stage then runs as before).
			{
				uint32_t liveMs = 0u, waited = 0u;
				while (waited < 10000u && liveMs < 1500u) { IOSleep(100); waited += 100u; liveMs = n48dcn::dp2LinkLive() ? liveMs + 100u : 0u; }
				N48LOG("native-boot: third display waits for DP2 first - DP2 link %s after %u ms - local patch m6-routing D", liveMs >= 1500u ? "stable" : "NOT stable (timeout)", waited);
			}
			const char *stop = nullptr; uint64_t sv = 0; bool changed = false;
			static const uint64_t pages3[3] = { 0x204ull, 0x205ull, 0x206ull };
			for (uint64_t page : pages3) {
				const IOReturn kr = accelExperiment(98, nullptr, nullptr, nullptr, x, page);
				if (kr != kIOReturnSuccess || !verb_ok(98)) { stop = "status page"; sv = x[0]; break; }
			}
			bool published3 = false;
			const NbStep *sq3 = ::n48d2_monb_on_c ? seq3c : seq;      // local 3display
			const size_t sq3n = ::n48d2_monb_on_c ? sizeof(seq3c) / sizeof(seq3c[0]) : sizeof(seq) / sizeof(seq[0]);
			for (size_t i = 0; !stop && i < sq3n; ++i) {
				const auto &s = sq3[i];
				if (i != 0) changed = true;
				bool ok = false;
				if (s.action == 95) {      // The firmware commands go through the second-display engine's sender (verb 95 is the pre-OS ring protocol only: status 22 under the loaded DAL firmware)
					Navi48Dp2Report *tr = IONew(Navi48Dp2Report, 1);
					if (!tr) { stop = s.name; sv = 0xffull; break; }
					const uint32_t bad = n48dcn::dp2ThirdTemplate((uint32_t)(s.arg >> 32), tr, bringupContext());
					ok = !bad && tr->rc == 0u;
					x[0] = (uint64_t)tr->rc | ((uint64_t)tr->reason << 8) | ((uint64_t)tr->stage << 16) | ((uint64_t)tr->value << 32);
					if (i == 0 && tr->commands != 0u) changed = true;
					IODelete(tr, Navi48Dp2Report, 1);
				} else {
					const IOReturn kr = accelExperiment(s.action, nullptr, nullptr, nullptr, x, s.arg);
					ok = kr == kIOReturnSuccess && verb_ok(s.action);
				}
				if (i == 0 && ok) changed = true;
				if (!ok) { stop = s.name; sv = x[0]; break; }
				if (s.action == 105) published3 = true;
				IOSleep(100);
			}
			char t3[200];
			if (!stop && published3) {
				IOService *n3 = Navi48DisplayNub::published();      // slot 0 first: display index 1, the HDMI display's nub
				bool c3 = false;
				for (unsigned i = 0; i < 80 && n3; ++i) { if ((c3 = n3->getClient() != nullptr)) break; IOSleep(100); }
				if (!c3) { setProperty("Navi48,ThirdDisplay", "published, but no framebuffer attached to its nub: the activation stops (unplug the HDMI monitor and restart)"); fail("display-nub-client-3", n3 != nullptr, 0, 0); return; }
				third = 1u; displays = 3u;
				setProperty("Navi48,NativeBootDisplays", displays, 32);
				snprintf(t3, sizeof t3, "lit: HDMI on pipe 2 at 1920x1080@60, display index 1, after %llu ms (the main display's rate round is not armed with three displays)", ms());
				N48LOG("native-boot: THIRD display (HDMI, pipe 2) prepared and published after %llu ms", ms());
			} else {
				third = changed ? 2u : 0u;
				snprintf(t3, sizeof t3, "not lit: stopped at %s (%#llx), %s", stop ? stop : "?", (unsigned long long)sv, changed ? "after a change to pipe 2: two displays, the main rate round is not armed this boot" : "nothing changed: two displays as before");
				N48LOG("native-boot: third display %s", t3);
			}
			setProperty("Navi48,ThirdDisplay", t3);
		}
	} else mutated = true;   // 850: with one display the first changing step is the Metal nub below; from here on a stop is a "failed", not a "skipped"

	// Generic 4K DSC boot promote (navi48-dp4k=1|2): if GOP booted a non-reference 4K DSC monitor at a lower resolution
	// (e.g. 1024x768), promote pipe 0 to native 4K60 on the same DP connector BEFORE foreignClockRun / Metal nub.
	if (foreign && !mainHdmi && !hdmi && !third && !dp2 && !hdmic && n48dcn::dp4kLevel() >= 1u && pci && amdgpu::card_profile_for_device(0x7550) == &amdgpu::card()) {
		uint8_t *ped = (uint8_t *)IOMalloc(1024);
		if (ped) {
			uint32_t pn = nb_framebuffer_edid(pci, amdgpu::dp_edid_key(), ped, 1024u);
			if (pn >= 128u && ped[126] != 0u) {
				char fk[48]; snprintf(fk, sizeof(fk), "%s-Full", amdgpu::dp_edid_key());
				uint8_t *full = (uint8_t *)IOMalloc(1024);
				if (full) {
					uint32_t fn = 0;
					for (unsigned i = 0; i < 10 && (fn = nb_framebuffer_edid(pci, fk, full, 1024u)) < 256u; ++i) IOSleep(100);
					if (fn >= 256u && (fn % 128u) == 0u && memcmp(full, ped, 128) == 0) { memcpy(ped, full, fn); pn = fn; }
					IOFree(full, 1024);
				}
			}
			(void)n48dcn::bind(this);
			const bool consoleResized = nb_framebuffer_ready(pci, "RDNA4,ConsoleResized");
			if (n48dcn::dp4kNeedsPromote(ped, pn)) {
				const bool gateOk = n48dp4k::promote_gate_ok(consoleResized, bootFbOff, vramBase) && refreshResizedConsole();
				if (!gateOk) {
					char snote[180];
					snprintf(snote, sizeof(snote), "skipped: consoleResized=%u bootFbOff=0x%llx vramBase=0x%llx (keeping firmware raster)",
					         (unsigned)consoleResized, (unsigned long long)bootFbOff, (unsigned long long)vramBase);
					setProperty("Navi48,Dp4kPromote", snote);
					N48LOG("native-boot: dp4k boot promote %s", snote);
				} else {
					static char pnote[520]; pnote[0] = 0;
					const uint32_t prc = n48dcn::dp4kBootPromote(ped, pn, pnote, sizeof(pnote));
					setProperty("Navi48,Dp4kPromote", pnote[0] ? pnote : "failed");
					N48LOG("native-boot: dp4k boot promote rc %u after %llu ms: %s", prc, ms(), pnote);
					if (prc != 0u) { IOFree(ped, 1024); fail("dp4k-promote", prc, 0, 0); return; }
					mutated = true;
				}
			}
			IOFree(ped, 1024);
		}
	}
	// Safety invariant: if RDNA4FB resized the boot console to 4K for dp4k (not role swap) but OTG0 was not promoted (e.g. unsupported
	// multi-display layout or missing EDID), stop cleanly before starting Metal rather than scanning a mismatched 4K console on a <4K pipe.
	if (foreign && !gRoleSwapConsole && n48dcn::dp4kLevel() >= 1u && pci && nb_framebuffer_ready(pci, "RDNA4,ConsoleResized")) {
		(void)n48dcn::bind(this);
		if (!n48dcn::dp4kOtgActive4k()) { fail("dp4k-promote-unpromoted", 99, 0, 0); return; }
	}

	// 880 (route J stage 2a, amd/n48_foreign_clock_pure.h): beside a foreign main display, the DISPCLK / DPPCLK floor of 720 MHz through the
	// owned pre-desktop chain. Here: before the Metal nub and the restart window (the firmware stops answering clock messages after the
	// native WindowServer start). Trial switch NVRAM navi48-foreign-clk=1. Whatever it ends in, the boot goes on (the displays keep their modes).
	if (foreign && !dp2 && nb_switch_on("navi48-foreign-clk")) {      // 882: with a second display it ran before the second link (above)
		(void)n48dcn::bind(this);
		char fc[224];
		const uint32_t frc = n48dcn::foreignClockRun(false, fc, sizeof(fc));
		setProperty("Navi48,ForeignClock", fc[0] ? fc : "not run");
		N48LOG("native-boot: foreign clock floor rc %u after %llu ms: %s", frc, ms(), fc);
	}

	// 4. the Metal nub; the accelerator must attach.
	// 847: the publication's gate wants a native session with its Hello done (n48metal::publish_verdict: hello, then the S1b result).
	// The service's helper opens the native user client, says Hello (selector 0), reads the info (selector 1), publishes (19) and
	// closes. 846 published without a session and was refused (kIOReturnNotReady). The same four steps, in the kernel:
	amdgpu::BringupContext *bctx = bringupContext();
	amdgpu::N1cRef nref {};
	const IOReturn orc = bctx ? amdgpu::n1c_open(*bctx, false, &nref) : kIOReturnNotReady;
	if (orc != kIOReturnSuccess) { fail("native-open", 0, (unsigned long long)orc, 0); return; }
	uint64_t hello[4] = {};
	const IOReturn hrc = amdgpu::n1c_hello(nref, N48N_ABI_VERSION, 0, hello);
	if (hrc != kIOReturnSuccess) { amdgpu::n1c_close(nref, "native-boot (hello refused)"); fail("native-hello", 0, (unsigned long long)hrc, hello[0]); return; }
	n48n_info ninfo;
	(void)amdgpu::n1c_query_info(nref, &ninfo);
	uint64_t pub[4] = {};
	const IOReturn pr = Navi48MetalNub::selectorPublish(this, 0, pub);
	amdgpu::n1c_close(nref, "native-boot");      // the helper closes right after the publication, too
	if (pr != kIOReturnSuccess || pub[0] != 1) { fail("metal-nub", 0, (unsigned long long)pr, pub[0]); return; }
	IOService *mnub = Navi48MetalNub::published();
	bool mclient = false;
	for (unsigned i = 0; i < 80 && mnub; ++i) { if ((mclient = mnub->getClient() != nullptr)) break; IOSleep(100); }
	if (!mclient) { fail("accelerator", mnub != nullptr, 0, 0); return; }
	(void)mnub->waitQuiet(5ull * 1000000000ull);
	N48LOG("native-boot: Metal nub published, accelerator attached after %llu ms", ms());

	// 5. adopt, AGDC, framebuffer name, arm: the same result checks as the service
	auto verb = [&](uint32_t action, uint64_t arg) { for (auto &v : x) v = 0; return accelExperiment(action, nullptr, nullptr, nullptr, x, arg) == kIOReturnSuccess; };
	bool adopted = false;
	for (unsigned i = 0; i < 20 && !adopted; ++i) {       // the accelerator's own start may still be finishing: "no accelerator / busy" is retried for 2 s
		if (verb(83, 0) && x[0] == 0 && (x[1] & 13) == 13 && x[2] != 0 && x[3] == displays && x[7] == displays && x[12] == displays && (x[9] & 15) == 11 && !(x[9] & 64)) adopted = true;
		else IOSleep(100);
	}
	if (!adopted) { fail("adopt", 83, x[0], x[3] | (x[9] << 16)); return; }
	if (!verb(88, 1) || !(x[0] == 0 || x[0] == 12) || (x[1] & 3) != 3 || x[2] == 0) { fail("agdc", 88, x[0], x[1]); return; }
	if (!verb(78, 1) || x[0] != 1 || !(x[1] == 0 || x[1] == 9) || x[2] < 1 || x[2] > 7 || x[6] != 0x34414e4452444d41ull) { fail("fbname", 78, x[0], x[6]); return; }
	if (!nb_marker_create()) { fail("marker", 0, 0, 0); return; }
	if (!verb(84, 1) || x[0] != 0 || (x[1] & 15) != 15 || (x[1] & 64) || x[2] != 1 || (x[5] & 13) != 13 || x[6] == 0) { fail("arm", 84, x[0], x[1]); return; }
	// 849: WindowServer's start opens a GPU client, closes it and opens the real one (848 trial boot: session 2 opened and closed, session 3
	// stayed). A WindowServer client close while armed is the auto-disarm rule (K1): the pipes were disarmed seconds after this activation,
	// the picture kept working through the GPU-composited scanout, but no vblank stamps were written any more ("pipe not armed") and macOS
	// paced both displays at its 30 Hz fallback. The service's flow has the same close inside its operator restart window (verb 90), which
	// tolerates every WindowServer client close for 15 s. The same window here, right after the arm (the service's result check). A refusal
	// is not fatal for the desktop (it is 848's state), so it is recorded and the activation still counts.
	if (!verb(90, 0) || x[0] != 0 || x[1] != 1 || x[2] == 0 || x[2] > 15000 || x[7] != 1 || x[8] != 0) {
		snprintf(bootNote, sizeof(bootNote), "restart-window refused v0=%#llx v1=%#llx v7=%#llx: the first WindowServer client close will disarm the pipes", (unsigned long long)x[0], (unsigned long long)x[1], (unsigned long long)x[7]);
		setProperty("Navi48,NativeBootNote", bootNote);
		N48LOG("native-boot: %s", bootNote);
	}
	setProperty("Navi48,NativeBoot", "active");
	setProperty("Navi48,NativeBootMs", static_cast<uint64_t>(ms()), 32);
	// 851 (N3): the rates come from the driver too. Nothing is started here: the reconciler's deferred call looks twice a second
	// and starts the first transition when macOS has selected a high rate and the engine's own plan shows the ready boot state.
	n48dcn::dpSetOneDisplay(!hdmi);   // 852 (H2); 0.1.156: unchanged with the third display (stage 1): no rate round is armed there, the second display's and the video paths keep today's layout: without the HDMI display the transition engines' second-display (pipe 2) parts are vacuous (858: also in the DisplayPort layout)
	// 858: with the second DisplayPort display the 4K stays at 60 Hz (pipe 1 holds detile buffer the high-rate profiles take; the rounds refuse)
	// 859 (C3 M-D): the rate engines know that pipe 1 is the second display (its three "unused pipe" rows are vacuous), so the 4K's rates work
	// in this layout too. For the engines this is the no-HDMI case: armed with 1 (the plan's HDMI rows do not exist).
	n48dcn::dpSetSecondPipe1(dp2 || hdmic);   // The HDMI monitor on PHY C also sits on pipe 1
	// Option 4, stage 5 (dcn/navi48_dp2_engine_rows_pure.h n48e2r::boot): a foreign DisplayPort main display on connector 1 and the qualified 4K
	// as the second DisplayPort display. With NVRAM / boot-arg navi48-4k2=1 the 4K engine is taken to the second display: its view goes on
	// (nothing is written), the second display lists 120 / 144 / 160 Hz, and the boot's first transition is armed below. Anything else: as before.
	if (!decided4k) decide4k();      // no second DisplayPort display was lit: the decision is still told (off, and why)
	if (foreign) setProperty("Navi48,BootRates", "unsupported: the main display is not the qualified one (its firmware mode stays)");
	// The main monitor's own rates are a trial switch again, NVRAM navi48-mainrates=1 (the same switch RDNA4FB reads: without it
	// the framebuffer driver refuses the list anyway). 0.1.93 turned the kernel half on by default on the RX 9060 XT desktop step and
	// panicked there with one monitor (register read before the display layer was bound, 3 Dec 2026).
	// ON by default on every RDNA4 card (RDNA4FB 0.0.46 the same): a monitor the rate engines are not qualified on listed ONE mode
	// (an XFX RX 9070 XT with an LG 2560 x 1440 144 Hz monitor, 4 Dec 2026: no refresh rate menu at all). The engine ran on a tester's RX 9060 XT
	// since 0.1.94 (60 <-> 75 Hz). NVRAM navi48-nomainrates=1 = off (the name RDNA4FB reads too); navi48-mainrates=1 still means on.
	const bool mainRates = nb_nvram_u32("navi48-nomainrates") != 1u || nb_nvram_u32("navi48-mainrates") == 1u;
	if (foreign && !mainRates) setProperty("Navi48,MainRates", "off (NVRAM navi48-nomainrates=1)");
	if (foreign && mainRates && mainHdmi) setProperty("Navi48,MainRates", "off: the main display is an HDMI monitor (its firmware mode stays; the rate list drives a DisplayPort link)");
	if (n48mainhdmi::main_rates(foreign, mainRates, mainHdmi) && pci) {      // (global monitor modes) the foreign monitor's own rates (Navi48MainRates.h)
		uint8_t *ed = (uint8_t *)IOMalloc(1024);
		if (ed) {
			// The COMPLETE EDID (RDNA4FB 0.0.48 "<key>-Full"). The base block alone has the monitor's first timings only: a monitor whose
			// high rates are detailed timings of the extension listed ONE mode (GB-2717FF alone on DisplayPort, 4 Dec 2026: "1 mode(s) ... from the EDID").
			// RDNA4FB publishes it right after the base block; an EDID with extensions is waited for briefly, an older RDNA4FB leaves the base block.
			uint32_t n = nb_framebuffer_edid(pci, amdgpu::dp_edid_key(), ed, 1024u);
			const uint32_t baseLen = n;
			if (n >= 128u && ed[126] != 0u) {
				char fullKey[48]; snprintf(fullKey, sizeof(fullKey), "%s-Full", amdgpu::dp_edid_key());
				uint8_t *full = (uint8_t *)IOMalloc(1024);
				if (full) {
					uint32_t fn = 0;
					for (unsigned i = 0; i < 10 && (fn = nb_framebuffer_edid(pci, fullKey, full, 1024u)) < 256u; ++i) IOSleep(100);
					if (fn >= 256u && (fn % 128u) == 0u && memcmp(full, ed, 128) == 0) { memcpy(ed, full, fn); n = fn; }
					IOFree(full, 1024);
				}
			}
			N48LOG("native-boot: main display EDID: %u byte(s) (%u extension block(s) announced, base block %u byte(s))%s", n, n >= 128u ? ed[126] : 0u, baseLen,
			       (n >= 128u && ed[126] != 0u && n < 256u) ? "; the extension was not published: only the base block's timings can be listed" : "");
			n48dcn::mainRatesSetLower(nb_nvram_u32("navi48-mainnodepth") != 1u);      // Rates the link carries only at 8 bpc (NVRAM navi48-mainnodepth=1 = not listed)
			(void)n48dcn::bind(this);   // The display layer first (with one monitor nothing had bound it here: null read = panic in 0.1.93)
			uint32_t dp4kRc = 1u;
			if (n48dcn::dp4kLevel() >= 1u && third == 0u && !dp2 && !hdmic) {
				dp4kRc = n48dcn::dp4kInit(ed, n, hdmi ? 2u : 1u);
				N48LOG("native-boot: dp4k (tier %u): %s (rc %u)", n48dcn::dp4kLevel(), dp4kRc == 0u ? "4K DSC modes offered" : "fallback to mainRatesInit", dp4kRc);
			}
			if (dp4kRc != 0u) {
				const uint32_t mr = n48dcn::mainRatesInit(ed, n);
				N48LOG("native-boot: main display rates (%s): %s (rc %u)", "default on", mr == 0u ? "the monitor's own modes are offered" : "not started", mr);
			}
			IOFree(ed, 1024);
		}
	}      // 879: not "off": the rate service then stands down (worker.py kernel_rates) instead of trying its own transition
	else if (mainHdmi) { }      // An HDMI main display: nothing to arm (Navi48,BootRates says "unsupported", Navi48,MainRates says why)
	else if (third != 0u) setProperty("Navi48,BootRates", third == 1u ? "not armed: three displays (stage 1: no three-pipe rate profile yet; the main display keeps its firmware mode)" : "not armed: the third display's stage stopped after a change to pipe 2");
	else if (nb_rates_on() && gS3LightLevel != 6u) n48dcn::dpWantBootArm(hdmi ? 2u : 1u);      // Cold light level 6 = the activation at 60 Hz only
	else setProperty("Navi48,BootRates", gS3LightLevel == 6u ? "off (cold light level 6)" : "off");
	// Option 4, stage 5: the 4K engine serves the second display: the want tick reads the second display's selection and starts the boot's
	// first transition itself (one attempt per boot, only when the engine's read-only plan shows the ready boot state through the view).
	if (second4k) n48dcn::dpWantBootArm(1u);
	n48dcn::vrrArm();      // Variable refresh on every DisplayPort monitor that announces it (navi48_vrr_tick.inc)
	N48LOG("native-boot: ACTIVE after %llu ms: %llu display pipe(s) adopted and armed before WindowServer's first display configuration", ms(), (unsigned long long)displays);
	if (gS3Resume) s3ResumeArm();      // NVRAM navi48-s3=1: this boot may sleep; the driver brings the card back itself (s3_resume.inc)
	if (amdgpu::card().kind == amdgpu::CardKind::Navi44) {
		// Only the RX 9060 XT sensor trial sets this personality property.
		const bool trial = getProperty("Navi48,N44SensorsDefault") == kOSBooleanTrue;
		if (nb_nvram_read("navi48-n44sensors", trial)) startSensors();
	}
}
