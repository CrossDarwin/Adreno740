/* SPDX-License-Identifier: MIT */
/* Host unit tests for N3-import gpu-import-coherent-exp=0/1/2/3:
 *   - Default off (0): exact baseline maintenance & non-coherent rw import mappings.
 *   - Audit-first shadow mode (1): zero mapping changes, zero skipped cleans, accurate
 *     candidate & rejection counters (scanout >=16M, DPU surfaceFenceProgress, cross-VM shared,
 *     same-VM self-alias, CPU write / untagged, incomplete manifest), dirty-line fail-safe trip.
 *   - Guarded experiment mode (2): submit-clean skip only for verified single-owner non-scanout
 *     rw intermediates with unchanged cpu_tag & suspend_epoch; WorkComplete & [walk] intact;
 *     sleep/wake invalidation & hang/fault hard-fail-safe.
 *   - Mode 3 refuses writable WB-IS mappings, including explicit WB-IS requests. */
#include "XnuMemoryFixture.h"
#include "NativeAdrenoUserClient.h"
#include "NativeAdrenoSubmitDiagnostic.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

extern "C" volatile uint32_t native_adreno_io_coherent;
extern "C" volatile uint32_t native_adreno_owned_coherent;
extern "C" volatile uint32_t native_adreno_coherent_skips[4];
extern "C" volatile uint32_t native_adreno_maint_all;
extern "C" volatile uint32_t native_adreno_maint_scoped;
extern "C" volatile uint32_t native_adreno_impw_seed_skip;
extern "C" volatile uint32_t native_adreno_import_coherent_exp;
extern "C" volatile uint32_t native_adreno_import_coherent_exp_tripped;
extern "C" volatile uint64_t native_adreno_impw_coh_audit[16];
extern "C" volatile uint32_t native_adreno_walk_coherent[3];
extern "C" volatile uint64_t native_adreno_maint_kind[8][3];

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #x); std::exit(1); } } while (0)

extern "C" void native_adreno_submit_rejected(uint32_t, uint32_t, uint32_t,
    uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t) {}

#define SMMU_BYTES 0x40000
#define CB 0x22000

static uint64_t gPhysCleanCalls = 0;
static uint64_t gPhysAcquireCalls = 0;
static uint64_t gTableCleanCalls = 0;
static uint32_t gAuditDirtyToReport = 0;
static uint32_t gOwnedCoherentBootArg = 1;

extern "C" boolean_t PE_parse_boot_argn(const char *name, void *out, int size)
{
    if (!name || !out || size < 4) return 0;
    if (std::strcmp(name, "gpu-owned-coherent") == 0) {
        std::memcpy(out, &gOwnedCoherentBootArg, 4);
        return 1;
    }
    return 0;
}

static int mockLineAudit(uint64_t, size_t, uint32_t *dirty, uint32_t *stale)
{
    if (dirty) *dirty = gAuditDirtyToReport;
    if (stale) *stale = 0;
    return 0;
}

IOReturn NativeAdrenoQueryCpu4K(NativeAdrenoCpuState *out)
{
    CHECK(out);
    *out = {};
    return kIOReturnSuccess;
}

IOReturn NativeAdrenoMaintainOwnedPages(void *mapping, size_t bytes, NativeAdrenoCacheOperation op)
{
    CHECK(mapping && bytes && !(((uintptr_t)mapping | bytes) & 4095));
    ++fixture.cache_calls;
    if (op == NativeAdrenoClean) ++gTableCleanCalls;
    return kIOReturnSuccess;
}

IOReturn NativeAdrenoMaintainPhysicalPages(uint64_t physical, size_t bytes, NativeAdrenoCacheOperation op)
{
    CHECK(physical && bytes && !((physical | bytes) & 4095));
    ++fixture.physical_calls;
    fixture.physical_bytes += bytes;
    if (op == NativeAdrenoClean || op == NativeAdrenoCleanInvalidate) ++gPhysCleanCalls;
    if (op == NativeAdrenoInvalidate || op == NativeAdrenoCleanInvalidate) ++gPhysAcquireCalls;
    return kIOReturnSuccess;
}

IOReturn NativeAdrenoSetPagesCacheMode(const NativeAdrenoPhysicalSpan *, size_t, bool) { return kIOReturnSuccess; }
IOReturn NativeAdrenoReassertWriteCombined(const NativeAdrenoPhysicalSpan *, size_t, uint32_t *) { return kIOReturnSuccess; }

static uint32_t mmio[SMMU_BYTES / 4];
static ArmSmmu4KIo smmuio;
static ArmSmmu4KStreamState streams;
static ArmSmmu4KStream routes[2] = {{2, 0}, {4, 1}};
static ArmSmmu4KStreamResult route_result;
static ArmSmmu4KContextConfig context;
static ArmSmmu4KContextImage context_image;

static int mread32(void *, size_t at, uint32_t *v) { *v = mmio[at / 4]; return 0; }
static int mread64(void *, size_t at, uint64_t *v) { std::memcpy(v, mmio + at / 4, 8); return 0; }
static int mwrite32(void *, size_t at, uint32_t v) { mmio[at / 4] = v; return 0; }
static int mwrite64(void *, size_t at, uint64_t v) { std::memcpy(mmio + at / 4, &v, 8); return 0; }
static int mbarrier(void *) { return 0; }

struct CpPeer {
    std::vector<uint32_t> regs;
    CpPeer() : regs(0x10000, 0) {}
};
static CpPeer cp;
static uint64_t clock_us = 1000;
static int cwrite(void *, uint32_t reg, uint32_t v) { cp.regs[reg] = v; return 0; }
static int cread(void *, uint32_t reg, uint32_t *v) { *v = cp.regs[reg]; return 0; }
static int cbarrier(void *) { return 0; }
static int cpublish(void *, const volatile uint32_t *, size_t) { return 0; }
static int cacquire(void *, volatile uint32_t *, size_t) { return 0; }
static uint64_t cnow(void *) { return clock_us; }
static int cidle(void *) { clock_us += 1000; return 0; }

static uint32_t ringmem[8192], fencemem[1024];
static NativeAdrenoRingIo ringio{&cp, cwrite, cread, cbarrier, nullptr, nullptr};
static NativeAdrenoRingCache ringcache{&cp, cpublish, cacquire};
static NativeAdrenoRingClock ringclock{&cp, cnow, cidle};

struct Harness {
    NativeAdrenoTablePages tables;
    ArmSmmu4KLiveArena arena;
    ArmSmmu4KLiveState state{};
    ArmSmmu4KLiveVisibility visibility;
    NativeAdrenoVm vm;
    NativeAdrenoRing ring;
    NativeAdrenoSubmit submit;
    NativeAdrenoUserClient client;
    uint64_t next_iova = 0x2010000;
    uint64_t next_va = 0x20000000;
    uint64_t ib_handle = 0;

    void init(size_t arena_bytes = 0x2000000, size_t max_pages = 16384) {
        std::memset(mmio, 0, sizeof(mmio));
        streams = (ArmSmmu4KStreamState){};
        smmuio = (ArmSmmu4KIo){nullptr, SMMU_BYTES, mread32, mread64, mwrite32, mwrite64, mbarrier};
        mmio[0x20 / 4] = (1u << 30) | (1u << 27) | (4u << 9) | 8;
        mmio[0x24 / 4] = 0x40000010;
        mmio[0x28 / 4] = 0x1433;
        mmio[0] = 0x436;
        for (unsigned i = 0; i < 8; ++i) mmio[(0xc00 + 4 * i) / 4] = 0x20000;
        mmio[0x800 / 4] = (1u << 31) | 9;
        mmio[0xc00 / 4] = 3;
        cp = CpPeer{};
        clock_us = 1000;
        std::memset(ringmem, 0, sizeof(ringmem));
        std::memset(fencemem, 0, sizeof(fencemem));
        CHECK(NativeAdrenoPrepareSmmuMemory(&tables, 32, 40, 0x2000000, arena_bytes, 0, max_pages,
                                            &arena, &state, &visibility) == kIOReturnSuccess);
        context = (ArmSmmu4KContextConfig){
            .lower = &arena.config, .lower_tables = &state.tables,
            .id0 = mmio[0x20 / 4], .id2 = mmio[0x28 / 4], .asid = 1, .coherent_walk = 1,
            .stall_on_fault = 0, .continue_after_fault = 1
        };
        ArmSmmu4KContextConfig actual = context;
        CHECK(ArmSmmu4KEncodeContext(&actual, &context_image) == ArmSmmu4KSuccess);
        mmio[0x1008 / 4] = context_image.cbar;
        mmio[0x1808 / 4] = context_image.cba2r;
        mmio[CB / 4] = context_image.sctlr;
        mmio[(CB + 0x10) / 4] = context_image.tcr2;
        mmio[(CB + 0x30) / 4] = context_image.tcr;
        std::memcpy(mmio + (CB + 0x20) / 4, &context_image.ttbr0, 8);
        std::memcpy(mmio + (CB + 0x28) / 4, &context_image.ttbr1, 8);
        mmio[(CB + 0x38) / 4] = context_image.mair0;
        CHECK(ArmSmmu4KAttachStreams(&smmuio, &streams, routes, 2, 2, &context, &route_result) == ArmSmmu4KSuccess);
        NativeAdrenoVmRegion lower = {&tables, &arena, &state};
        CHECK(vm.attach(&smmuio, &context, &streams, &lower, nullptr, 32, 1000) == kIOReturnSuccess);
        CHECK(ring.attach(&ringio, &ringcache, ringmem, sizeof(ringmem), 0x100000,
                          fencemem, sizeof(fencemem), 0x108000) == kIOReturnSuccess);
        CHECK(submit.attach(&vm, &ring) == kIOReturnSuccess);
        client.setStatsSlot(0);
        CHECK(client.open(NativeAdrenoAbiVersion, &vm, &submit, &ring, 32, 40) == kIOReturnSuccess);

        NativeAdrenoAbiBoAlloc alloc = {4096, 12, 0};
        NativeAdrenoAbiBoAllocReply arep{};
        CHECK(client.allocBo(&alloc, &arep) == kIOReturnSuccess);
        ib_handle = arep.handle;
        NativeAdrenoAbiBoMap mreq = {ib_handle, 0x2000000, 3u, 0u, 2u, 0u};
        NativeAdrenoAbiBoMapReply mrep{};
        CHECK(client.mapBo(&mreq, &mrep) == kIOReturnSuccess);
    }

    uint64_t allocIova(size_t bytes) {
        const uint64_t r = next_iova;
        next_iova += (bytes + 0xFFFF) & ~uint64_t(0xFFFF);
        return r;
    }

    uint64_t importAndMap(size_t bytes, unsigned perms = 3u, unsigned wb = 0u) {
        NativeAdrenoAbiBoImport ireq = {next_va, bytes};
        next_va += (bytes + 0xFFFF) & ~uint64_t(0xFFFF);
        NativeAdrenoAbiBoAllocReply irep{};
        CHECK(client.importBo(&ireq, current_task(), &irep) == kIOReturnSuccess);
        NativeAdrenoAbiBoMap mreq = {irep.handle, allocIova(bytes), perms, wb, wb ? 3u : 2u, 0u};
        NativeAdrenoAbiBoMapReply mrep{};
        CHECK(client.mapBo(&mreq, &mrep) == kIOReturnSuccess);
        return irep.handle;
    }

    void freeImport(uint64_t handle) {
        NativeAdrenoAbiBoFree freq = {handle};
        CHECK(client.freeBo(&freq) == kIOReturnSuccess);
    }

    void submitWrite(uint64_t handle, uint32_t pages, uint64_t cpu_tag, bool complete_manifest = true, bool writes = true) {
        NativeAdrenoAbiSubmitManifest req{};
        req.base.queue = 0;
        req.base.buffer_count = 1;
        req.base.buffers[0] = {ib_handle, 0x2000000, 256};
        req.manifest_flags = NativeAdrenoManifestFlagHasManifest |
                             (complete_manifest ? NativeAdrenoManifestFlagComplete : 0u) |
                             (cpu_tag ? NativeAdrenoManifestFlagHasCpuTags : 0u);
        req.manifest_seq = 1;
        req.access_count = 1;
        req.accesses[0].handle = handle;
        req.accesses[0].offset_pages = 0;
        req.accesses[0].pages_and_flags = (pages & NativeAdrenoAccessPageCountMask) |
                                          NativeAdrenoAccessFlagRead | (writes ? uint32_t(NativeAdrenoAccessFlagWrite) : 0u);
        req.accesses[0].cpu_tag = cpu_tag;
        NativeAdrenoAbiSubmitReply rep{};
        CHECK(client.submitManifest(&req, &rep, &ringclock) == kIOReturnSuccess);
        fencemem[1] = rep.fence;
        CHECK(submit.retireCompleted() == kIOReturnSuccess);
    }

    void teardown() {
        CHECK(client.releaseAll(&ringclock, 1000) == kIOReturnSuccess);
        if (ring.lastSubmitted()) {
            fencemem[1] = ring.lastSubmitted();
            CHECK(ring.wait(ring.lastSubmitted(), &ringclock, 1000, nullptr) == NativeAdrenoRingFenceComplete);
        }
        CHECK(submit.detach() == kIOReturnSuccess);
        CHECK(ring.detach() == kIOReturnSuccess);
        CHECK(vm.detach() == kIOReturnSuccess);
        CHECK(tables.release() == kIOReturnSuccess);
    }
};

static void resetGlobals(uint32_t exp_mode)
{
    native_adreno_io_coherent = 1;
    native_adreno_owned_coherent = 1;
    native_adreno_maint_all = 0;
    native_adreno_maint_scoped = 1;
    native_adreno_impw_seed_skip = 1;
    native_adreno_import_coherent_exp = exp_mode;
    native_adreno_import_coherent_exp_tripped = 0;
    std::memset((void *)native_adreno_impw_coh_audit, 0, sizeof(native_adreno_impw_coh_audit));
    std::memset((void *)native_adreno_coherent_skips, 0, sizeof(native_adreno_coherent_skips));
    std::memset((void *)native_adreno_maint_kind, 0, sizeof(native_adreno_maint_kind));
    native_adreno_walk_coherent[0] = 0;
    native_adreno_walk_coherent[1] = 0;
    native_adreno_walk_coherent[2] = 0;
    native_adreno_line_audit = nullptr;
    gAuditDirtyToReport = 0;
    gPhysCleanCalls = 0;
    gPhysAcquireCalls = 0;
    gTableCleanCalls = 0;
    fixture.self_alias_imports = false;
}

int main()
{
    /* 1. Default OFF (mode 0): zero audit/exp activity, every rw write cleaned normally, [walk] intact. */
    {
        resetGlobals(0);
        Harness h;
        h.init();
        const uint64_t bo = h.importAndMap(8192);
        CHECK(native_adreno_walk_coherent[2] > 0);
        CHECK(gTableCleanCalls > 0);
        gPhysCleanCalls = 0;
        h.submitWrite(bo, 2, 100);
        h.submitWrite(bo, 2, 100);
        CHECK(gPhysCleanCalls >= 2);
        CHECK(native_adreno_impw_coh_audit[2] == 0);
        CHECK(native_adreno_impw_coh_audit[8] == 0);
        CHECK(native_adreno_impw_coh_audit[10] == 0);
        // Mode 0 retains the baseline read seed across suspend.
        const auto cleans = gPhysCleanCalls;
        h.submit.noteSuspend();
        h.submitWrite(bo, 2, 100, true, false);
        CHECK(gPhysCleanCalls == cleans);
        CHECK(native_adreno_impw_coh_audit[15] == 0);
        NativeAdrenoVm::tripImportCoherentExp(1u << 0);
        CHECK(!NativeAdrenoVm::importCoherentExpTripped());
        h.freeImport(bo);
        h.teardown();
    }

    /* 2. Mode 1 (Shadow-Audit): never skips cleans, never changes mappings; verifies all rejection gates
     *    and dirty-line fail-safe trip. */
    {
        resetGlobals(1);
        Harness h;
        h.init();
        const uint64_t bo = h.importAndMap(8192);
        /* 2a: First submit cleans (establishes tag=200); second submit with same tag is a shadow candidate,
         *     but STILL performs actual clean (audit-only!). */
        gPhysCleanCalls = 0;
        h.submitWrite(bo, 2, 200);
        CHECK(native_adreno_impw_coh_audit[6] == 1); /* rejected_cpu_dirty_or_untagged on 1st write */
        const uint64_t cleans_after_1 = gPhysCleanCalls;
        CHECK(cleans_after_1 > 0);
        h.submitWrite(bo, 2, 200);
        CHECK(gPhysCleanCalls > cleans_after_1); /* MUST NOT skip clean in mode 1! */
        CHECK(native_adreno_impw_coh_audit[2] == 1); /* shadow_candidates == 1 */
        CHECK(native_adreno_impw_coh_audit[3] == 8); /* 8 KiB */
        CHECK(native_adreno_impw_coh_audit[8] == 0); /* 0 actual skips */
        CHECK(native_adreno_impw_coh_audit[10] == 0); /* 0 WB-IS maps */

        /* 2b: DPU scanout registration via surfaceFenceProgress rejects the surface! */
        NativeAdrenoWriteTarget tgt{};
        CHECK(NativeAdrenoVm::extractSurfaceTarget(h.client.memoryOf(bo), &tgt));
        NativeAdrenoSurfaceFenceInfo sfi{};
        CHECK(h.submit.surfaceFenceProgress(tgt.first_pa, tgt.mid_pa, tgt.last_pa, &sfi));
        h.submitWrite(bo, 2, 200);
        CHECK(native_adreno_impw_coh_audit[4] == 1); /* rejected_scanout */
        CHECK(native_adreno_impw_coh_audit[2] == 1); /* not counted as candidate */

        /* 2c: Same-VM self-aliased import is rejected as aliased. */
        fixture.self_alias_imports = true;
        const uint64_t aliased = h.importAndMap(8192);
        fixture.self_alias_imports = false;
        h.submitWrite(aliased, 2, 300);
        h.submitWrite(aliased, 2, 300);
        CHECK(native_adreno_impw_coh_audit[5] >= 1); /* rejected_aliased_or_shared */

        /* 2d: Cross-VM shared page tracked in GlobalImportIndex is rejected as shared. */
        const uint64_t shared = h.importAndMap(8192);
        h.submitWrite(shared, 2, 400);
        h.submit.trackImportedSurfaceMap(h.client.memoryOf(shared)); /* simulate 2nd VM mapping same pages */
        const uint64_t prev_rej_shared = native_adreno_impw_coh_audit[5];
        h.submitWrite(shared, 2, 400);
        CHECK(native_adreno_impw_coh_audit[5] == prev_rej_shared + 1);
        h.submit.trackImportedSurfaceUnmap(h.client.memoryOf(shared));

        /* 2e: Incomplete manifest rejected. */
        h.submitWrite(shared, 2, 400, false);
        CHECK(native_adreno_impw_coh_audit[7] == 1);

        /* 2f: Shadow line audit finding dirty line trips hard-fail-safe bit3. */
        const uint64_t dirty_bo = h.importAndMap(8192);
        h.submitWrite(dirty_bo, 2, 500);
        native_adreno_line_audit = mockLineAudit;
        gAuditDirtyToReport = 2;
        h.submitWrite(dirty_bo, 2, 500);
        CHECK(native_adreno_impw_coh_audit[13] == 1);
        CHECK(native_adreno_impw_coh_audit[14] == 2);
        CHECK((native_adreno_import_coherent_exp_tripped & (1u << 3)) != 0);

        h.freeImport(dirty_bo);
        h.freeImport(shared);
        h.freeImport(aliased);
        h.freeImport(bo);
        h.teardown();
    }

    /* 3. Mode 2 (Guarded submit-clean skip): skips ONLY verified single-owner non-scanout intermediate;
     *    CPU write (tag change), sleep/wake, and fail-safe trip all force clean; WorkComplete & [walk] intact! */
    {
        resetGlobals(2);
        Harness h;
        h.init();
        const uint64_t bo = h.importAndMap(8192);
        const uint64_t walk_cleans_before = native_adreno_walk_coherent[2];
        CHECK(walk_cleans_before > 0);
        h.submitWrite(bo, 2, 600); /* 1st submit cleans & records tag=600 */
        const uint64_t cleans_before = gPhysCleanCalls;
        const uint64_t acq_before = gPhysAcquireCalls;
        h.submitWrite(bo, 2, 600); /* 2nd submit with same tag -> submit clean skipped, WorkComplete STILL runs! */
        CHECK(native_adreno_impw_coh_audit[8] == 1);
        CHECK(native_adreno_impw_coh_audit[9] == 8);
        /* WorkComplete acquireImportedScoped runs dc civac -> gPhysAcquireCalls increments, and only 1 phys op (acquire) ran! */
        CHECK(gPhysAcquireCalls > acq_before);
        CHECK(gPhysCleanCalls - cleans_before == gPhysAcquireCalls - acq_before);

        /* CPU write bumps tag -> MUST NOT skip! */
        h.submitWrite(bo, 2, 601);
        CHECK(native_adreno_impw_coh_audit[8] == 1);
        CHECK(native_adreno_impw_coh_audit[6] >= 1);

        /* Sleep/wake invalidates clean tag -> MUST force clean even with same tag=601! */
        h.submit.noteSuspend();
        h.submitWrite(bo, 2, 601);
        CHECK(native_adreno_impw_coh_audit[15] == 1);
        CHECK(native_adreno_impw_coh_audit[8] == 1); /* did NOT skip after wake */

        /* Now re-established at new suspend epoch -> skips again. */
        h.submitWrite(bo, 2, 601);
        CHECK(native_adreno_impw_coh_audit[8] == 2);

        /* Hard-fail-safe trip (hang/recovery) permanently stops skipping! */
        NativeAdrenoVm::tripImportCoherentExp(1u << 0);
        h.submitWrite(bo, 2, 601);
        CHECK(native_adreno_impw_coh_audit[8] == 2);
        CHECK(native_adreno_impw_coh_audit[12] >= 1);

        /* [walk] page-table cleans stayed 100% intact. */
        CHECK(native_adreno_walk_coherent[0] == 0);
        CHECK(native_adreno_walk_coherent[2] >= walk_cleans_before);

        h.freeImport(bo);
        h.teardown();
    }

    // Mode 3 cannot install writable WB-IS even when the client explicitly requests it.
    {
        resetGlobals(3);
        Harness h;
        h.init();
        const uint64_t skips = native_adreno_coherent_skips[0];
        const uint64_t bo = h.importAndMap(8192, 3u, 1u);
        CHECK(native_adreno_impw_coh_audit[10] == 0);
        CHECK(native_adreno_impw_coh_audit[11] == 1);
        CHECK(native_adreno_coherent_skips[0] == skips);
        native_adreno_impw_seed_skip = 2;  // Legacy write skips cannot bypass the experimental latch.
        NativeAdrenoVm::tripImportCoherentExp(1u << 1);
        NativeAdrenoVm::tripImportCoherentExp(1u << 2);
        CHECK(native_adreno_import_coherent_exp_tripped == 6u);
        CHECK(native_adreno_impw_coh_audit[1] == 6u);
        h.submitWrite(bo, 2, 700);
        const auto cleans = gPhysCleanCalls;
        h.submitWrite(bo, 2, 700);
        CHECK(gPhysCleanCalls > cleans);
        CHECK(native_adreno_impw_coh_audit[8] == 0);
        h.freeImport(bo);
        h.teardown();
    }
    // gpu-maint-all overrides guarded skips while still refusing the requested writable WB mapping.
    {
        resetGlobals(3);
        native_adreno_maint_all = 1;
        Harness h;
        h.init();
        const auto skips = native_adreno_coherent_skips[0];
        const uint64_t bo = h.importAndMap(8192, 3u, 1u);
        CHECK(!NativeAdrenoVm::importCoherentExpMode());
        CHECK(native_adreno_impw_coh_audit[11] == 1);
        CHECK(native_adreno_coherent_skips[0] == skips);
        h.freeImport(bo);
        h.teardown();
    }
    std::puts("PASS: test_import_coherent_exp (baseline, audit, guarded skip, WB-IS refusal)");
    return 0;
}
