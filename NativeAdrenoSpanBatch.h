/* SPDX-License-Identifier: MIT */
#ifndef NATIVE_ADRENO_SPAN_BATCH_H
#define NATIVE_ADRENO_SPAN_BATCH_H
#include "NativeAdrenoMemory.h"
#include <stdint.h>

/* Validates a span table entry and advances `prev_end` for strictly monotonic, non-overlapping
 * virtual-offset ordering. */
static inline IOReturn NativeAdrenoCheckSpanOrder(const NativeAdrenoPhysicalSpan &s,uint64_t &prev_end,bool &have_prev)
{
    if(!s.bytes || s.offset>UINT64_MAX-s.bytes)return kIOReturnBadArgument;
    if(have_prev && s.offset<prev_end)return kIOReturnBadArgument;
    prev_end=s.offset+s.bytes;
    have_prev=true;
    return kIOReturnSuccess;
}

static inline IOReturn NativeAdrenoCheckOverlappingSpan(const NativeAdrenoPhysicalSpan &s)
{
    if(!s.physical || ((s.offset|s.physical|s.bytes)&4095) || s.physical>UINT64_MAX-s.bytes)
        return kIOReturnBadArgument;
    return kIOReturnSuccess;
}

/* Walks [offset, offset+bytes) across a strictly ordered, non-overlapping span table in bounded runs
 * of up to 64 pages across span boundaries.
 * - Leading spans before `offset` are skipped BEFORE `beginBatch()` (preemption enabled).
 * - Inside `beginBatch()..endBatch()`, every span transition advances `expected` by >= 4 KiB
 *   (strictly contiguous coverage, rejecting overlaps/out-of-order/holes), and stops IMMEDIATELY
 *   when `expected == range_end` without scanning any trailing spans.
 * - Guarantees balanced `beginBatch()`/`endBatch()` on every error exit. */
template <typename Hooks>
static inline IOReturn NativeAdrenoRunPhysicalSpanBatches(
    const NativeAdrenoPhysicalSpan *spans,size_t span_count,size_t offset,size_t bytes,
    NativeAdrenoCacheOperation op,Hooks &hooks,size_t *out_maintained_bytes=nullptr)
{
    if(out_maintained_bytes)*out_maintained_bytes=0;
    if(!spans || !span_count || !bytes || ((offset|bytes)&4095) || offset>SIZE_MAX-bytes ||
        (unsigned)op>(unsigned)NativeAdrenoInvalidate)
        return kIOReturnBadArgument;
    const uint64_t range_begin=(uint64_t)offset;
    const uint64_t range_end=(uint64_t)offset+(uint64_t)bytes;
    size_t idx=0;
    uint64_t prev_end=0;
    bool have_prev=false;
    /* Skip leading non-overlapping spans with preemption enabled while enforcing monotonic order. */
    while(idx<span_count) {
        const NativeAdrenoPhysicalSpan &s=spans[idx];
        const IOReturn ord=NativeAdrenoCheckSpanOrder(s,prev_end,have_prev);
        if(ord)return ord;
        if(prev_end>range_begin)break;
        ++idx;
    }
    if(idx>=span_count)return kIOReturnBadArgument;
    if(spans[idx].offset>range_begin)return kIOReturnBadArgument; /* gap at range_begin */
    const IOReturn first_ok=NativeAdrenoCheckOverlappingSpan(spans[idx]);
    if(first_ok)return first_ok;

    uint64_t expected=range_begin;
    uint64_t span_pos=expected-spans[idx].offset;
    uint64_t span_end=(range_end<prev_end?range_end:prev_end)-spans[idx].offset;
    size_t maintained_bytes=0;

    while(expected<range_end) {
        size_t line=0;
        const IOReturn begin_status=hooks.beginBatch(&line);
        if(begin_status) {
            if(out_maintained_bytes)*out_maintained_bytes=maintained_bytes;
            return begin_status;
        }
        unsigned run=0;
        IOReturn status=kIOReturnSuccess;
        while(run<64 && expected<range_end) {
            const NativeAdrenoPhysicalSpan &s=spans[idx];
            while(run<64 && span_pos<span_end) {
                const uint64_t page=s.physical+span_pos;
                span_pos+=4096;
                ++run;
                status=hooks.maintainPage(page,op,line);
                if(status)break;
                expected+=4096;
                maintained_bytes+=4096;
            }
            if(status || expected>=range_end)break;
            /* Current span exhausted before range_end: next span must start contiguously at `expected`. */
            ++idx;
            if(idx>=span_count) {status=kIOReturnBadArgument;break;}
            const NativeAdrenoPhysicalSpan &ns=spans[idx];
            status=NativeAdrenoCheckSpanOrder(ns,prev_end,have_prev);
            if(status)break;
            if(ns.offset!=expected) {status=kIOReturnBadArgument;break;}
            status=NativeAdrenoCheckOverlappingSpan(ns);
            if(status)break;
            span_pos=0;
            span_end=(range_end<prev_end?range_end:prev_end)-ns.offset;
        }
        hooks.endBatch();
        if(status) {
            if(out_maintained_bytes)*out_maintained_bytes=maintained_bytes;
            return status;
        }
    }
    if(out_maintained_bytes)*out_maintained_bytes=maintained_bytes;
    return kIOReturnSuccess;
}

/* Shared chunk-level walker (identical ordering/contiguity/overflow/early-stop rules) for host-test fallback. */
template <typename OnChunk>
static inline IOReturn NativeAdrenoWalkPhysicalSpanChunks(
    const NativeAdrenoPhysicalSpan *spans,size_t span_count,size_t offset,size_t bytes,
    NativeAdrenoCacheOperation op,OnChunk &&on_chunk)
{
    if(!spans || !span_count || !bytes || ((offset|bytes)&4095) || offset>SIZE_MAX-bytes ||
        (unsigned)op>(unsigned)NativeAdrenoInvalidate)
        return kIOReturnBadArgument;
    const uint64_t range_begin=(uint64_t)offset;
    const uint64_t range_end=(uint64_t)offset+(uint64_t)bytes;
    size_t idx=0;
    uint64_t prev_end=0;
    bool have_prev=false;
    while(idx<span_count) {
        const NativeAdrenoPhysicalSpan &s=spans[idx];
        const IOReturn ord=NativeAdrenoCheckSpanOrder(s,prev_end,have_prev);
        if(ord)return ord;
        if(prev_end>range_begin)break;
        ++idx;
    }
    if(idx>=span_count || spans[idx].offset>range_begin)return kIOReturnBadArgument;
    uint64_t expected=range_begin;
    while(expected<range_end) {
        const NativeAdrenoPhysicalSpan &s=spans[idx];
        const IOReturn ok=NativeAdrenoCheckOverlappingSpan(s);
        if(ok)return ok;
        const uint64_t chunk_end=range_end<prev_end?range_end:prev_end;
        const size_t chunk=(size_t)(chunk_end-expected);
        const IOReturn status=on_chunk(s.physical+(expected-s.offset),chunk);
        if(status)return status;
        expected=chunk_end;
        if(expected>=range_end)break;
        ++idx;
        if(idx>=span_count)return kIOReturnBadArgument;
        const IOReturn ord=NativeAdrenoCheckSpanOrder(spans[idx],prev_end,have_prev);
        if(ord)return ord;
        if(spans[idx].offset!=expected)return kIOReturnBadArgument;
    }
    return kIOReturnSuccess;
}

#endif
