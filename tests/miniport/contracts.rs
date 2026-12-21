//! Exercise the registered miniport implementations with synthetic inputs.
//! The matching driver under test supplies all of the callback bodies.
use super::*;
use core::ptr::{from_mut, null_mut};
use std::boxed::Box;

// Keep the large per-adapter tables out of the ordinary test stack. The
// fixture has no physical device, hardware executor or GSP connection.
fn with_adapter(f: impl FnOnce(&mut WddmAdapterContext) + Send) {
    std::thread::scope(|scope| {
        std::thread::Builder::new()
            .stack_size(32 * 1024 * 1024)
            .spawn_scoped(scope, move || {
                let mut storage = Box::<WddmAdapterContext>::new_zeroed();
                let p = storage.as_mut_ptr();
                // SAFETY: initialize the typed objects before making a reference.
                // The remaining fields contain only raw pointers, atomic integers,
                // zero-valid queue storage, and integer arrays (as in AddDevice).
                let mut ctx = unsafe {
                    (&raw mut (*p).dxgk_interface).write(DxgkInterface::empty());
                    (&raw mut (*p).state_lock).write(SpinLock::uninit());
                    (&raw mut (*p).bar0_map).write(MappedBar0::unmapped());
                    (&raw mut (*p).adapter).write(GpuAdapter::new_added());
                    (&raw mut (*p).rm_server).write(RmServer::new());
                    (&raw mut (*p).device_group).write(rm_pool::DeviceGroup::default());
                    (&raw mut (*p).wddm_state).write(WddmState::new());
                    (&raw mut (*p).display).write(DisplayEngine::new());
                    storage.assume_init()
                };
                unsafe {
                    ctx.dispatch_mutex.init();
                    ctx.paging_mutex.init();
                    ctx.paging_events.init()
                };
                // Most contracts exercise callbacks after negotiation. Tests of
                // early queries explicitly start from an unselected model.
                ctx.model = driver_settings::DeviceModel::existing(0x2600, 0x2600);
                f(&mut ctx);
            })
            .unwrap()
            .join()
            .unwrap();
    });
}

#[test]
fn root_size_and_entry_count_are_both_outputs() {
    // 621.01 1419A03BF-3DB. Independent page-count expression and
    // boundary vectors for the narrow byte conversion and wide round-up.
    with_adapter(|ctx| {
        let inputs = (0u32..=4096).chain([
            0x1fff_fe00,
            0x1fff_fe01,
            0x1fff_ffff,
            0x2000_0000,
            0x2000_0001,
            u32::MAX,
        ]);
        for count in inputs {
            let pages = (count & 0x1fff_ffff).div_ceil(512);
            let mut a = DxgkArgGetRootPageTableSize {
                number_of_pte: count,
                physical_adapter_index: 0x55aa,
            };
            let size = unsafe { dxgk_ddi_get_root_page_table_size(from_mut(ctx).cast(), &mut a) };
            assert_eq!(
                (size, a.number_of_pte, a.physical_adapter_index),
                (pages as usize * 4096, pages * 512, 0x55aa),
                "input {count:#x}"
            );
        }
    });
}

#[test]
fn unavailable_root_query_preserves_input() {
    let mut a = DxgkArgGetRootPageTableSize {
        number_of_pte: 513,
        physical_adapter_index: 3,
    };
    let size = unsafe { dxgk_ddi_get_root_page_table_size(null_mut(), &mut a) };
    assert_eq!(
        (size, a.number_of_pte, a.physical_adapter_index),
        (0, 513, 3)
    );
    // Defensive policy outside the WDK contract. Stock dereferences args
    // even in its diagnostics, so no null-argument parity claim.
    assert_eq!(
        unsafe { dxgk_ddi_get_root_page_table_size(null_mut(), null_mut()) },
        0
    );
}

#[test]
fn vsync_boolean_all_sources() {
    with_adapter(|ctx| {
        ctx.display.init_zeroed();
        ctx.display.commit_mode(0, DisplayMode::UHD_4K_60);
        ctx.display.commit_mode(1, DisplayMode::UHD_4K_60);
        for enable in [true, false, false, true] {
            let status =
                unsafe { dxgk_ddi_control_interrupt(from_mut(ctx).cast(), 3, u8::from(enable)) };
            assert_eq!(status, 0);
            assert_eq!(ctx.wddm_state.interrupt_mask & 8 != 0, enable);
            assert_eq!(ctx.display.heads[0].vsync_enabled(), enable);
            assert_eq!(ctx.display.heads[1].vsync_enabled(), enable);
        }
    });
}

#[test]
fn vsync_v2_broadcasts_the_inverted_state_enum() {
    with_adapter(|ctx| {
        ctx.display.init_zeroed();
        ctx.display.commit_mode(0, DisplayMode::UHD_4K_60);
        ctx.display.commit_mode(1, DisplayMode::UHD_4K_60);
        for state in [0, 1, 0, 0, 1, 2] {
            let args = DxgkArgControlInterrupt2 {
                interrupt_type: 3,
                interrupt_state: state,
            };
            let status = unsafe { dxgk_ddi_control_interrupt2(from_mut(ctx).cast(), args) };
            assert_eq!(status, 0);
            assert_eq!(ctx.display.heads[0].vsync_enabled(), state == 0);
            assert_eq!(ctx.display.heads[1].vsync_enabled(), state == 0);
            assert_eq!(ctx.wddm_state.interrupt_mask & 8 != 0, state == 0);
        }
    });
}

#[test]
fn vsync_v3_checks_mappings_and_preserves_other_sources() {
    with_adapter(|ctx| {
        ctx.display.init_zeroed();
        ctx.display.commit_mode(0, DisplayMode::UHD_4K_60);
        ctx.display.commit_mode(1, DisplayMode::UHD_4K_60);
        let all = 0xffff_fffdu32;
        for (source, state, result, enabled) in [
            (1, 0, 0, 2),
            (0, 0, 0, 3),
            (1, 1, 0, 1),
            (2, 0, NtStatus::NOT_IMPLEMENTED.raw(), 1),
            (u32::MAX, 1, NtStatus::NOT_IMPLEMENTED.raw(), 1),
            (all, 1, 0, 0),
            (all, 0, 0, 3),
            (0, 2, 0, 2),
            (1, 1, 0, 0),
        ] {
            let args = DxgkArgControlInterrupt3 {
                interrupt_type: 3,
                interrupt_state: state,
                vid_pn_source_id: source,
            };
            let status = unsafe { dxgk_ddi_control_interrupt3(from_mut(ctx).cast(), &args) };
            assert_eq!(status, result);
            assert_eq!(ctx.display.heads[0].vsync_enabled(), enabled & 1 != 0);
            assert_eq!(ctx.display.heads[1].vsync_enabled(), enabled & 2 != 0);
            assert_eq!(ctx.wddm_state.interrupt_mask & 8 != 0, enabled != 0);
        }
    });
}

#[test]
fn non_vsync_does_not_alias_the_vsync_mask() {
    with_adapter(|ctx| {
        let a = DxgkArgControlInterrupt2 {
            interrupt_type: 35,
            interrupt_state: 1,
        };
        assert_eq!(
            unsafe { dxgk_ddi_control_interrupt2(from_mut(ctx).cast(), a) },
            NtStatus::NOT_IMPLEMENTED.raw()
        );
        assert_eq!(ctx.wddm_state.interrupt_mask, 0);
        assert!(!ctx.display.heads.iter().any(|h| h.vsync_enabled()));
    });
}

fn context(ctx: &mut WddmAdapterContext) -> WddmContextWrapper {
    WddmContextWrapper {
        device: 1,
        factory: nv_win_core::wddm_state::context::Factory::Ordinary,
        policy: nv_win_core::wddm_state::context::Policy {
            class: 1,
            grants: 0,
            primary_flags: 4,
            limit_ms: 2000,
        },
        adapter: from_mut(ctx),
        handle: 0xc0000001,
        node_ordinal: 0,
        physical_adapter: 0,
    }
}

#[test]
fn queue_allocation_failure_clears_handle_and_releases_reservation() {
    with_adapter(|ctx| {
        let mut c = context(ctx);
        // POD, all fields are integers and raw pointers.
        let mut a: DxgkArgCreateHwQueue = unsafe { core::mem::zeroed() };
        a.h_hw_queue = from_mut(&mut c).cast();
        crate::host::fail_next_allocation();
        let status = unsafe { dxgk_ddi_create_hw_queue(from_mut(&mut c).cast(), &mut a) };
        assert_eq!(status, NtStatus::INSUFFICIENT_RESOURCES.raw());
        assert!(a.h_hw_queue.is_null());
        // The failed wrapper must not consume any queue slots.
        for _ in 0..nv_win_core::wddm_state::MAX_WDDM_HW_QUEUES {
            ctx.wddm_state.create_hw_queue(c.handle, 0x20000).unwrap();
        }
        a.h_hw_queue = from_mut(&mut c).cast();
        let status = unsafe { dxgk_ddi_create_hw_queue(from_mut(&mut c).cast(), &mut a) };
        assert_eq!(status, NtStatus::INSUFFICIENT_RESOURCES.raw());
        assert!(a.h_hw_queue.is_null());
    });
}

#[test]
fn hardware_submit_rejects_missing_inputs_before_publication() {
    with_adapter(|ctx| {
        let mut queue = WddmHwQueueWrapper {
            adapter: from_mut(ctx),
            handle: ctx.wddm_state.create_hw_queue(0xc0000001, 0x20000).unwrap(),
            fence_mode: nv_win_core::scheduler::monitored_fence::Mode::Graphics3D,
        };
        let mut private = [0u64; 0x590 / 8];
        for missing in 0..4 {
            let mut a: DxgkArgSubmitCommandToHwQueue = unsafe { core::mem::zeroed() };
            if missing != 0 {
                a.h_hw_queue = from_mut(&mut queue).cast()
            }
            if missing != 1 {
                a.dma_buffer_private_data = private.as_mut_ptr().cast()
            }
            if missing != 2 {
                a.dma_buffer_virtual_address = 0x10000
            }
            if missing != 3 {
                a.dma_buffer_size = 32
            }
            a.dma_buffer_private_data_size = 0x590;
            a.hw_queue_progress_fence_id = 0x1_0000_0001;
            let status = unsafe { dxgk_ddi_submit_command_to_hw_queue(from_mut(ctx).cast(), &a) };
            assert_eq!(
                (
                    status,
                    ctx.wddm_state.hw_queue_submissions,
                    ctx.wddm_state.last_doorbell_token
                ),
                (NtStatus::INVALID_PARAMETER.raw(), 0, 0),
                "missing {missing}"
            );
            assert!(ctx.wddm_state.take_pending_interrupt().is_none());
            assert!(private.iter().all(|&x| x == 0));
        }
    });
}

#[test]
fn monitored_fence_missing_queue_leaves_all_outputs_alone() {
    with_adapter(|ctx| {
        let mut c = context(ctx);
        for op in [0, 1, 2, 3] {
            for len in [31, 32, 40, 43, 44] {
                let mut buffer = [0xabab_ababu32; 16];
                let mut value = 9u64;
                let mut a: DxgkArgSignalMonitoredFence = unsafe { core::mem::zeroed() };
                a.kernel_submission_type = op;
                a.p_dma_buffer = buffer.as_mut_ptr().cast();
                a.dma_size = len;
                a.monitored_fence_cpu_va = from_mut(&mut value).cast();
                a.monitored_fence_gpu_va = 0x10000;
                a.monitored_fence_value = 0x1_0000_0002;
                let status =
                    unsafe { dxgk_ddi_signal_monitored_fence(from_mut(&mut c).cast(), &mut a) };
                assert_eq!(status, NtStatus::INVALID_PARAMETER.raw());
                assert_eq!(
                    (a.p_dma_buffer, a.dma_size),
                    (buffer.as_mut_ptr().cast(), len)
                );
                assert_eq!((value, buffer), (9, [0xabab_abab; 16]));
                assert!(ctx.wddm_state.take_pending_interrupt().is_none());
            }
        }
    })
}

#[test]
fn monitored_fence_rejects_invalid_type_short_dma_and_never_writes_cpu_va() {
    with_adapter(|ctx| {
        let mut c = context(ctx);
        let mut q_args: DxgkArgCreateHwQueue = unsafe { core::mem::zeroed() };
        assert_eq!(
            unsafe { dxgk_ddi_create_hw_queue(from_mut(&mut c).cast(), &mut q_args) },
            NtStatus::SUCCESS.raw()
        );
        let h_queue = q_args.h_hw_queue;
        assert!(!h_queue.is_null());

        // Unsupported submission type 3 must fail with INVALID_PARAMETER and not touch CPU VA.
        let mut cpu_val = 7u64;
        let mut buf = [0xcccc_ccccu32; 16];
        let mut a: DxgkArgSignalMonitoredFence = unsafe { core::mem::zeroed() };
        a.kernel_submission_type = 3;
        a.p_dma_buffer = buf.as_mut_ptr().cast();
        a.dma_size = 64;
        a.monitored_fence_gpu_va = 0x0001_0000_0002_0000;
        a.monitored_fence_value = 0x1122_3344_5566_7788;
        a.monitored_fence_cpu_va = from_mut(&mut cpu_val).cast();
        a.h_hw_queue = h_queue;
        assert_eq!(
            unsafe { dxgk_ddi_signal_monitored_fence(from_mut(&mut c).cast(), &mut a) },
            NtStatus::INVALID_PARAMETER.raw()
        );
        assert_eq!(cpu_val, 7);
        assert_eq!(buf, [0xcccc_cccc; 16]);

        // Capacity < 44 B (floor(dma_size / 4) <= 10) must return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER.
        for short_len in [31u32, 32, 40, 43] {
            let mut a: DxgkArgSignalMonitoredFence = unsafe { core::mem::zeroed() };
            a.kernel_submission_type = 1;
            a.p_dma_buffer = buf.as_mut_ptr().cast();
            a.dma_size = short_len;
            a.monitored_fence_gpu_va = 0x0001_0000_0002_0000;
            a.monitored_fence_value = 42;
            a.monitored_fence_cpu_va = from_mut(&mut cpu_val).cast();
            a.h_hw_queue = h_queue;
            assert_eq!(
                unsafe { dxgk_ddi_signal_monitored_fence(from_mut(&mut c).cast(), &mut a) },
                0xC01E_0001u32 as i32
            );
            assert_eq!(a.p_dma_buffer, buf.as_mut_ptr().cast());
            assert_eq!(a.dma_size, short_len);
            assert_eq!(cpu_val, 7);
        }

        // Null DMA buffer with non-null CPU VA must NEVER write CPU VA from the CPU.
        let mut a: DxgkArgSignalMonitoredFence = unsafe { core::mem::zeroed() };
        a.kernel_submission_type = 1;
        a.dma_size = 64;
        a.monitored_fence_gpu_va = 0x10000;
        a.monitored_fence_value = 99;
        a.monitored_fence_cpu_va = from_mut(&mut cpu_val).cast();
        a.h_hw_queue = h_queue;
        let _ = unsafe { dxgk_ddi_signal_monitored_fence(from_mut(&mut c).cast(), &mut a) };
        assert_eq!(cpu_val, 7);

        // Valid 44 B submission on Graphics node (mode 1) with wide_signal=true emits 9 DW (36 B)
        // and updates p_dma_buffer, dma_size, and private_data+4.
        ctx.preemption_caps.wide_signal = true;
        let mut priv_data = [0u32; 4];
        priv_data[1] = 16;
        let mut a: DxgkArgSignalMonitoredFence = unsafe { core::mem::zeroed() };
        a.kernel_submission_type = 1;
        a.p_dma_buffer = buf.as_mut_ptr().cast();
        a.dma_size = 44;
        a.p_dma_buffer_private_data = priv_data.as_mut_ptr().cast();
        a.dma_buffer_private_data_size = 16;
        a.monitored_fence_gpu_va = 0x0000_00ab_cdef_1234;
        a.monitored_fence_value = 0x1122_3344_5566_7788;
        a.monitored_fence_cpu_va = from_mut(&mut cpu_val).cast();
        a.h_hw_queue = h_queue;
        assert_eq!(
            unsafe { dxgk_ddi_signal_monitored_fence(from_mut(&mut c).cast(), &mut a) },
            NtStatus::SUCCESS.raw()
        );
        let consumed = (a.p_dma_buffer as usize) - (buf.as_ptr() as usize);
        let expected_consumed = if ((buf.as_ptr() as usize + 36) & 0xfff) == 0 {
            44
        } else {
            36
        };
        assert_eq!(consumed, expected_consumed);
        assert_eq!(a.dma_size, 44 - expected_consumed as u32);
        assert_eq!(priv_data[1], 16 + expected_consumed as u32);
        assert_eq!(cpu_val, 7);
        assert_eq!(
            buf[..9],
            [
                0x2004_0056,
                0x5566_7788,
                0x1122_3344,
                0xcdef_1234,
                0x0000_00ab,
                0x2001_005a,
                0x0800_403c,
                0x2001_005a,
                0x1000_003f,
            ]
        );

        assert_eq!(
            unsafe { dxgk_ddi_destroy_hw_queue(h_queue) },
            NtStatus::SUCCESS.raw()
        );
    })
}

#[test]
fn submissions_use_their_own_pre_dispatch_status() {
    // C01, C02, C05 have three different outer error policies.
    let result = unsafe {
        [
            dxgk_ddi_submit_command(null_mut(), core::ptr::null()),
            dxgk_ddi_submit_command_virtual(null_mut(), core::ptr::null()),
            dxgk_ddi_submit_command_to_hw_queue(null_mut(), core::ptr::null()),
        ]
    };
    assert_eq!(
        result,
        [
            0,
            NtStatus::NOT_SUPPORTED.raw(),
            NtStatus::INVALID_PARAMETER.raw()
        ]
    );
}

#[test]
fn virtual_submission_without_private_pointer_does_not_reserve_a_lane() {
    with_adapter(|ctx| {
        let mut c = context(ctx);
        let mut a: DxgkArgSubmitCommandVirtual = unsafe { core::mem::zeroed() };
        a.h_context = from_mut(&mut c).cast();
        let seq = ctx.gp_sequences;
        let status = unsafe { dxgk_ddi_submit_command_virtual(from_mut(ctx).cast(), &a) };
        assert_eq!(status, NtStatus::NOT_SUPPORTED.raw());
        assert_eq!(ctx.gp_sequences, seq);
        assert_eq!(ctx.wddm_state.virtual_commands_submitted, 0);
        assert_eq!(ctx.d3d_q_tail.load(Ordering::Acquire), 0);
    });
}

#[test]
fn no_adapter_leaves_engine_query_and_reset_outputs_untouched() {
    let mut group = DxgkArgQueryDependentEngineGroup {
        node_ordinal: 0,
        engine_ordinal: 0,
        dependent_node_ordinal_mask: 0xaaaa_0000_5555_1111,
    };
    let mut status = [0, 0, 0xeeee_eeeeu32];
    let mut reset = [0, 0, 0xcccc_ccccu32];
    let results = unsafe {
        [
            dxgk_ddi_query_dependent_engine_group(null_mut(), from_mut(&mut group).cast()),
            dxgk_ddi_query_engine_status(null_mut(), status.as_mut_ptr().cast()),
            dxgk_ddi_reset_engine(null_mut(), reset.as_mut_ptr().cast()),
            dxgk_ddi_reset_hw_engine(null_mut(), reset.as_mut_ptr().cast()),
        ]
    };
    assert_eq!(
        (results, group.dependent_node_ordinal_mask, status, reset),
        (
            [
                0,
                0,
                NtStatus::INVALID_PARAMETER.raw(),
                NtStatus::INVALID_PARAMETER.raw()
            ],
            0xaaaa_0000_5555_1111,
            [0, 0, 0xeeee_eeee],
            [0, 0, 0xcccc_cccc]
        )
    );
}

#[test]
fn preemption_and_timeout_no_adapter_skip_dispatch() {
    let result = unsafe {
        [
            dxgk_ddi_preempt_command(null_mut(), core::ptr::null()),
            dxgk_ddi_reset_from_timeout(null_mut()),
            dxgk_ddi_restart_from_timeout(null_mut()),
        ]
    };
    assert_eq!(result, [0; 3]);
}

#[test]
fn missing_allocation_private_data_cannot_publish_an_opening() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let mut device = WddmDeviceWrapper {
            opens: allocation::Device::new(0),
            adapter: from_mut(ctx),
            handle: ctx.wddm_state.create_device(0).unwrap(),
        };
        let mut item: DxgkOpenAllocationInfo = unsafe { core::mem::zeroed() };
        item.h_allocation = 1;
        let mut a: DxgkArgOpenAllocation = unsafe { core::mem::zeroed() };
        a.p_open_allocation = &mut item;
        a.num_allocations = 1;
        let status = unsafe {
            dxgk_ddi_open_allocation(from_mut(&mut device).cast(), from_mut(&mut a).cast())
        };
        assert_eq!(status, NtStatus::INVALID_PARAMETER.raw());
        assert!(item.h_device_specific_allocation.is_null());
        assert_eq!(
            unsafe { dxgk_ddi_close_allocation(null_mut(), null_mut()) },
            0
        );
    });
}

#[test]
fn open_allocation_rejects_a_bad_second_item_and_out_of_range_subresource() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let mut device = WddmDeviceWrapper {
            opens: allocation::Device::new(0),
            adapter: from_mut(ctx),
            handle: ctx.wddm_state.create_device(0).unwrap(),
        };
        let mut private = [[0x5au8; 0x24b]; 2];
        let mut items: [DxgkOpenAllocationInfo; 2] = unsafe { core::mem::zeroed() };
        for (i, item) in items.iter_mut().enumerate() {
            item.h_allocation = i as u32 + 1;
            item.p_private_driver_data = private[i].as_mut_ptr().cast();
            item.private_driver_data_size = 0x24a;
        }
        let mut a: DxgkArgOpenAllocation = unsafe { core::mem::zeroed() };
        a.num_allocations = 2;
        a.p_open_allocation = items.as_mut_ptr();
        a.subresource_offset = 1234;
        a.pitch = 42;
        for (subresource, size) in [(0, 0x249), (0, 0x24b), (2, 0x24a), (u32::MAX, 0x24a)] {
            a.subresource_index = subresource;
            items[1].private_driver_data_size = size;
            let status = unsafe {
                dxgk_ddi_open_allocation(from_mut(&mut device).cast(), from_mut(&mut a).cast())
            };
            assert_eq!(status, NtStatus::INVALID_PARAMETER.raw());
            assert!(items
                .iter()
                .all(|i| i.h_device_specific_allocation.is_null()));
            assert_eq!(private, [[0x5au8; 0x24b]; 2]);
            assert_eq!((a.subresource_offset, a.pitch), (1234, 42));
        }
    });
}

// 621.01 141955a00 / 1419b5bd0 and indexed KMT control on the same
// single-member GB202 guest. Output4 has a pointer and a caller stride.
fn segment_query(ctx: &mut WddmAdapterContext, kind: u32, out: &mut [u8]) -> i32 {
    let mut input = 0u64;
    let mut q: DxgkArgQueryAdapterInfo = unsafe { core::mem::zeroed() };
    q.r#type = kind;
    q.input_data = from_mut(&mut input).cast();
    q.input_data_size = if kind == 11 { 4 } else { 8 };
    q.output_data = out.as_mut_ptr().cast();
    q.output_data_size = out.len() as u32;
    unsafe { dxgk_ddi_query_adapter_info(from_mut(ctx).cast(), &mut q) }
}

#[test]
fn disabled_pbmm_does_not_write_the_modern_queries() {
    with_adapter(|ctx| {
        for kind in [42, 43, 45] {
            let mut count = [0x77; 8];
            assert_eq!(
                segment_query(ctx, kind, &mut count),
                NtStatus::INVALID_PARAMETER.raw()
            );
            assert_eq!(count, [0x77; 8]);
        }
        let mut absent = [0u8; 0x28];
        assert_eq!(
            segment_query(ctx, 4, &mut absent),
            NtStatus::INVALID_PARAMETER.raw()
        );
        assert_eq!(absent, [0; 0x28]);
    });
}

#[test]
fn segment_query_preserves_zero_stride_on_the_count_pass() {
    with_adapter(|ctx| {
        let mut h = [0; 0x28];
        assert_eq!(segment_query(ctx, 11, &mut h), 0);
        assert_eq!(&h[..4], &2u32.to_le_bytes());
        assert_eq!(&h[0x20..], &[0; 8]);
        assert_eq!(&h[0x10..0x14], &1u32.to_le_bytes());
    });
}

#[test]
fn segment_provider_exports_the_coherent_aperture_before_bar1() {
    with_adapter(|ctx| {
        ctx.adapter.bar1.physical_address = 0x3828_0000_0000;
        ctx.adapter.bar1.size = 32u64 << 30;
        for stride in [0x58usize, 0x60, 0x68] {
            let mut h = [0; 0x28];
            let mut desc = [0u8; 0xd8];
            desc[stride * 2..].fill(0xa5);
            h[..4].copy_from_slice(&2u32.to_le_bytes());
            h[8..16].copy_from_slice(&(desc.as_mut_ptr() as usize).to_le_bytes());
            h[0x20..].copy_from_slice(&stride.to_le_bytes());
            assert_eq!(segment_query(ctx, 11, &mut h), 0);
            let flags = |off| u32::from_le_bytes(desc[off..off + 4].try_into().unwrap());
            assert_eq!(flags(0) & 0x180095, 0x100091);
            assert_eq!(flags(stride) & 0x180095, 0x080000);
            assert_eq!(&h[0x10..0x14], &1u32.to_le_bytes());
            assert_eq!(&desc[0x28..0x30], &[0; 8]);
            assert_eq!(&desc[stride + 0x28..stride + 0x30], &[0; 8]);
            assert!(desc[stride * 2..].iter().all(|&v| v == 0xa5));
        }
    });
}

#[test]
fn descriptor_writes_preserve_caller_flags_and_unused_fields() {
    let mut desc = [0x55; 0x68];
    fill_segment_descriptor4(0, 0, 0, Some(0x4_0000_0000), &mut desc).unwrap();
    assert_eq!(&desc[4..8], &[0x55; 4]);
    assert_eq!(desc[3], 0x55);
    assert_eq!(&desc[0x30..0x38], &[0x55; 8]);
    assert_eq!(&desc[0x38..0x3c], &[0; 4]);
    assert_eq!(&desc[0x40..0x58], &[0x55; 0x18]);
    assert_eq!(&desc[0x60..], &[0x55; 8]);
}

#[test]
fn paging_table_levels_use_the_provider_roles_and_keep_implicit_system_memory() {
    with_adapter(|ctx| {
        ctx.access.bind();
        for (id, leaf, parent) in [(0, 0x60f, 0x1e), (1, 0x60f, 0x1e), (2, 0x601, 0x12)] {
            let entries = [DxgkPte {
                flags: 1 | (id << 5),
                page_address: 0x820,
            }; 3];
            for level in [0, 1, 2, 3] {
                let mut out = [0xaaaa_aaaa_aaaa_aaaau64; 8];
                let mut arg: DxgkArgBuildPagingBuffer = unsafe { core::mem::zeroed() };
                arg.operation = 11;
                let mut system = context(ctx);
                system.node_ordinal = nv_win_core::wddm_state::PAGING_NODE;
                arg.h_system_context = from_mut(&mut system).cast();
                let u = unsafe {
                    &mut *arg
                        .payload
                        .as_mut_ptr()
                        .cast::<DxgkBuildPagingUpdatePageTable>()
                };
                u.page_table_level = level;
                u.page_table_address_lo = out.as_mut_ptr() as u64;
                u.p_page_table_entries = entries.as_ptr();
                u.num_page_table_entries = 3;
                assert_eq!(
                    unsafe {
                        dxgk_ddi_build_paging_buffer(
                            from_mut(ctx).cast(),
                            from_mut(&mut arg).cast(),
                        )
                    },
                    0
                );
                let bits = if level == 0 { leaf } else { parent };
                assert_eq!(arg.multipass_offset, 3);
                for i in 0..3 {
                    let index = if level == 1 { 2 * i + 1 } else { i };
                    assert_eq!(out[index], 0x820000 | bits, "level {level} segment {id}");
                    if level == 1 {
                        assert_eq!(out[index - 1], 0x10);
                    }
                }
            }
        }
    });
}

#[test]
fn paging_progress_is_a_logical_entry_count_and_complete_reentry_touches_nothing() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let primary = [DxgkPte {
            flags: 3,
            page_address: 0,
        }];
        let secondary = [DxgkPte {
            flags: 0x41,
            page_address: 0x124,
        }];
        let mut words = [0x55u64; 12];
        let mut arg: DxgkArgBuildPagingBuffer = unsafe { core::mem::zeroed() };
        arg.operation = 11;
        let mut system = context(ctx);
        system.node_ordinal = nv_win_core::wddm_state::PAGING_NODE;
        arg.h_system_context = from_mut(&mut system).cast();
        arg.multipass_offset = 1;
        let u = unsafe {
            &mut *arg
                .payload
                .as_mut_ptr()
                .cast::<DxgkBuildPagingUpdatePageTable>()
        };
        u.page_table_level = 1;
        u.flags = 1;
        u.start_index = 2;
        u.num_page_table_entries = 3;
        u.p_page_table_entries = primary.as_ptr();
        u.p_page_table_entries_64kb = secondary.as_ptr();
        u.page_table_address_lo = words.as_mut_ptr() as u64;
        assert_eq!(
            unsafe {
                dxgk_ddi_build_paging_buffer(from_mut(ctx).cast(), from_mut(&mut arg).cast())
            },
            0
        );
        assert_eq!(arg.multipass_offset, 3);
        assert_eq!(
            words,
            [0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 8, 0, 8, 0, 0x55, 0x55]
        );
        words.fill(0x44);
        assert_eq!(
            unsafe {
                dxgk_ddi_build_paging_buffer(from_mut(ctx).cast(), from_mut(&mut arg).cast())
            },
            0
        );
        assert_eq!(words, [0x44; 12]);
    });
}

#[test]
fn paging_declines_gpu_virtual_and_unknown_physical_segment_before_progress() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let mut arg: DxgkArgBuildPagingBuffer = unsafe { core::mem::zeroed() };
        arg.operation = 11;
        let mut system = context(ctx);
        system.node_ordinal = nv_win_core::wddm_state::PAGING_NODE;
        arg.h_system_context = from_mut(&mut system).cast();
        for mode in [1, 2] {
            let u = unsafe {
                &mut *arg
                    .payload
                    .as_mut_ptr()
                    .cast::<DxgkBuildPagingUpdatePageTable>()
            };
            u.update_mode = mode;
            u.num_page_table_entries = 2;
            assert_eq!(
                unsafe {
                    dxgk_ddi_build_paging_buffer(from_mut(ctx).cast(), from_mut(&mut arg).cast())
                },
                NtStatus::NOT_SUPPORTED.raw()
            );
            assert_eq!(arg.multipass_offset, 0);
        }
    });
}

#[test]
fn paging_missing_large_allocation_rejects_before_updating_either_bank() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let mut arg: DxgkArgBuildPagingBuffer = unsafe { core::mem::zeroed() };
        arg.operation = 11;
        let mut system = context(ctx);
        system.node_ordinal = nv_win_core::wddm_state::PAGING_NODE;
        arg.h_system_context = from_mut(&mut system).cast();
        let primary = [
            DxgkPte {
                flags: 0x41,
                page_address: 0x100,
            },
            DxgkPte {
                flags: 0x441,
                page_address: 0x400,
            },
        ];
        let mut words = [0x44u64; 4];
        let u = unsafe {
            &mut *arg
                .payload
                .as_mut_ptr()
                .cast::<DxgkBuildPagingUpdatePageTable>()
        };
        u.page_table_level = 1;
        u.p_page_table_entries = primary.as_ptr();
        u.page_table_address_lo = words.as_mut_ptr() as u64;
        u.num_page_table_entries = 2;
        assert_eq!(
            unsafe {
                dxgk_ddi_build_paging_buffer(from_mut(ctx).cast(), from_mut(&mut arg).cast())
            },
            NtStatus::NOT_SUPPORTED.raw()
        );
        assert_eq!(arg.multipass_offset, 0);
        assert_eq!(words, [0x44; 4]);
    });
}

fn private_allocation(selectors: [u8; 3]) -> [u8; 0x24a] {
    let mut private = [0u8; 0x24a];
    private[..4].copy_from_slice(&nv_win_abi::wddm::NVL_ESC_SIGNATURE.to_le_bytes());
    private[4..8].copy_from_slice(&0x0001_0004u32.to_le_bytes());
    private[8..12].copy_from_slice(&0x24au32.to_le_bytes());
    private[12..16].copy_from_slice(&0x4e56_4458u32.to_le_bytes());
    private[0x72] = selectors[0];
    private[0x76] = selectors[1];
    private[0x7a] = selectors[2];
    private[0x112..0x116].copy_from_slice(&4096u32.to_le_bytes());
    private
}

// Private payload at +10. Selectors at +72/+76/+7a are inputs from
// the UMD. The write mask is restricted to the read mask at 1418d12d3.
fn check_placement(selectors: [u8; 3], explicit: u8, kind: u32, expected: [u32; 4]) {
    with_adapter(move |ctx| {
        let mut private = private_allocation(selectors);
        private[0x7e] = explicit;
        if kind == 5 {
            private[0x17] |= 1;
        }
        private[0x1e6..0x1ea].copy_from_slice(&kind.to_le_bytes());
        let mut info: DxgkAllocationInfo = unsafe { core::mem::zeroed() };
        info.p_private_driver_data = private.as_mut_ptr().cast();
        info.private_driver_data_size = private.len() as u32;
        let id =
            unsafe { create_allocation_record(ctx, &mut info) }.expect("valid ordinary placement");
        let stored = unsafe { (*info.h_allocation.cast::<allocation::Backing>()).entry };
        assert_eq!(stored.handle, id);
        let output = [
            info.supported_read_segment_set,
            info.supported_write_segment_set,
            info.preferred_segment,
            info.eviction_segment_set,
        ];
        unsafe { release_allocation_record(ctx, info.h_allocation) };
        assert_eq!(output, expected, "selectors {selectors:?}");
        assert_eq!(stored.segment_id, expected[2] & 31);
    });
}

#[test]
fn independent_read_write_and_public_eviction_masks() {
    check_placement([3, 1, 1], 0, 0, [3, 2, 2, 1]);
    check_placement([3, 2, 2], 0, 0, [3, 1, 1, 1]);
    check_placement([1, 3, 1], 0, 0, [2, 2, 2, 1]);
}

#[test]
fn private_masks_encode_both_preference_orders_and_the_fifth_slot() {
    check_placement([3, 3, 1], 0, 0, [3, 3, 0x0100_1002, 1]);
    check_placement([3, 3, 2], 0, 0, [3, 3, 0x0200_2001, 1]);
    check_placement([0x43, 0x43, 1], 0, 0, [3, 3, 0x0104_1002, 1]);
    check_placement([0x42, 0x42, 2], 0, 0, [1, 1, 0x0100_1001, 1]);
}

#[test]
fn selectors_default_translate_and_obey_explicit_segment_override() {
    check_placement([0, 0, 2], 0, 0, [1, 1, 1, 1]);
    check_placement([8, 8, 8], 0, 0, [1, 1, 1, 1]);
    check_placement([0x20, 0x20, 0x20], 0, 0, [1, 1, 1, 1]);
    check_placement([3, 3, 1], 1, 5, [1, 1, 1, 1]);
    check_placement([3, 3, 2], 2, 5, [2, 2, 2, 1]);
    check_placement([3, 3, 1], 1, 4, [3, 3, 0x0100_1002, 1]);
}

#[test]
fn invalid_private_allocation_does_not_publish_or_rewrite_data() {
    with_adapter(|ctx| {
        for case in 0..13 {
            let mut p = private_allocation([1, 1, 1]);
            let mut info: DxgkAllocationInfo = unsafe { core::mem::zeroed() };
            info.private_driver_data_size = p.len() as u32;
            info.p_private_driver_data = p.as_mut_ptr().cast();
            info.allocation_priority = 0x1234;
            match case {
                0 => info.p_private_driver_data = null_mut(),
                1 => info.private_driver_data_size = 0xf,
                2 => p[0] ^= 1,
                3 => p[6] = 2,
                4 => p[8] -= 1,
                5 => p[12..16].fill(0),
                6 => p[0x75] = 1,
                7 => p[0x77] = 1,
                8 => p[0x7b] = 1,
                9 => p[0x7a] = 0,
                10 => p[0x7a] = 3,
                11 => {
                    p[0x22] = 1;
                    p[0x72] |= 0x80;
                }
                _ => p[0x76] = 4,
            }
            let saved = p;
            let status = unsafe { create_allocation_record(ctx, &mut info) };
            if status.is_ok() {
                unsafe { release_allocation_record(ctx, info.h_allocation) };
            }
            assert_eq!(status, Err(NtStatus::INVALID_PARAMETER), "case {case}");
            assert_eq!(info.allocation_priority, 0x1234);
            assert!(info.h_allocation.is_null());
            assert_eq!(p, saved);
        }
    });
}

#[test]
fn segment_capacity_admits_equality_and_uses_the_union() {
    with_adapter(|ctx| {
        ctx.adapter.bar1.physical_address = 0x3828_0000_0000;
        ctx.adapter.bar1.size = 32 << 20;
        for (size, selectors, ok) in [
            (32 << 20, [1, 1, 1], true),
            ((32 << 20) + 4096, [1, 1, 1], false),
            ((32 << 20) + 4096, [3, 1, 1], true),
            (4096, [0x80, 0x80, 0x80], false),
        ] {
            let mut private = private_allocation(selectors);
            private[0x112..0x116].copy_from_slice(&u32::to_le_bytes(size));
            let mut info: DxgkAllocationInfo = unsafe { core::mem::zeroed() };
            info.private_driver_data_size = private.len() as u32;
            info.p_private_driver_data = private.as_mut_ptr().cast();
            let result = unsafe { create_allocation_record(ctx, &mut info) };
            if result.is_ok() {
                unsafe { release_allocation_record(ctx, info.h_allocation) };
            }
            if ok {
                assert!(result.is_ok());
            } else {
                assert_eq!(result, Err(NtStatus::NO_MEMORY));
                assert!(info.h_allocation.is_null());
            }
        }
    });
}

fn call_standard(
    ctx: &mut WddmAdapterContext,
    kind: u32,
    index: u32,
    data: &mut [u32; 10],
    p: &mut [u8; 0x24a],
) -> i32 {
    let mut args = [
        kind as u64,
        data.as_mut_ptr() as u64,
        p.as_mut_ptr() as u64,
        p.len() as u64,
        0,
        u64::from(index) << 32,
    ];
    unsafe {
        dxgk_ddi_get_standard_allocation_driver_data(from_mut(ctx).cast(), args.as_mut_ptr().cast())
    }
}

#[test]
fn unlinked_standard_allocation_has_no_adapter_mask_or_duplicate_size() {
    with_adapter(|ctx| {
        for (kind, selector, usage) in [(1, 1, 0x804u32), (2, 0x40, 0x1200), (3, 0x40, 0x2200)] {
            let mut p = [0x77; 0x24a];
            let mut data = [33, 9, 21, 60, 1, 0, 0, 0, 0, 0];
            assert_eq!(call_standard(ctx, kind, 0, &mut data, &mut p), 0);
            assert_eq!(&p[0x92..0x94], &[0; 2]);
            assert_eq!(&p[0x116..0x11e], &[0; 8]);
            assert_eq!(&p[0x20..0x24], &usage.to_le_bytes());
            assert_eq!([p[0x72], p[0x76], p[0x7a]], [selector; 3]);
            assert_eq!(
                call_standard(ctx, kind, 1, &mut data, &mut p),
                NtStatus::INVALID_PARAMETER.raw()
            );
        }
    });
}

#[test]
fn successful_allocation_clears_the_input_fields_and_preserves_priority() {
    with_adapter(|ctx| {
        for (input, expected) in [
            (0u32, 0x7810_0000u32),
            (0x7800_0000, 0x7800_0000),
            (0xa000_0000, 0xa000_0000),
        ] {
            let mut p = private_allocation([1, 1, 1]);
            p[0x8a..0x8e].copy_from_slice(&input.to_le_bytes());
            let mut info: DxgkAllocationInfo = unsafe { core::mem::zeroed() };
            info.p_private_driver_data = p.as_mut_ptr().cast();
            info.private_driver_data_size = p.len() as u32;
            info.flags2 = u32::MAX;
            unsafe { create_allocation_record(ctx, &mut info) }.unwrap();
            unsafe { release_allocation_record(ctx, info.h_allocation) };
            assert_eq!(info.allocation_priority, expected);
            assert!(info.p_private_driver_data.is_null());
            assert_eq!(info.private_driver_data_size, 0);
            assert_eq!(info.flags2, 0);
        }
    });
}

#[test]
fn allocation_size_selects_width_and_serializes_the_final_extent() {
    with_adapter(|ctx| {
        for (wide, x, y, rows, pitch, expected) in [
            (false, 0x4000, 0, 1, 4096, Some(0x4000u64)),
            (false, 0x1000, 0, 4, 4096, Some(0x4000)),
            (true, 0, 0x3000, 1, 4096, Some(0x3000)),
            (false, 0x1000, 0x2000, 1, 4096, None),
            (true, 0x2000, 0x2000, 1, 4096, None),
        ] {
            let mut p = private_allocation([2, 2, 2]);
            p[0x10..0x18].copy_from_slice(&(u64::from(wide) << 50).to_le_bytes());
            p[0x6a..0x6e].copy_from_slice(&u32::to_le_bytes(rows));
            p[0x10e..0x112].copy_from_slice(&u32::to_le_bytes(pitch));
            p[0x112..0x116].copy_from_slice(&u32::to_le_bytes(x));
            p[0x116..0x11e].copy_from_slice(&u64::to_le_bytes(y));
            p[0xce..0xd6].copy_from_slice(&0x1000u64.to_le_bytes());
            let mut info: DxgkAllocationInfo = unsafe { core::mem::zeroed() };
            info.p_private_driver_data = p.as_mut_ptr().cast();
            info.private_driver_data_size = p.len() as u32;
            let res = unsafe { create_allocation_record(ctx, &mut info) };
            if res.is_ok() {
                unsafe { release_allocation_record(ctx, info.h_allocation) };
            }
            match expected {
                Some(n) => {
                    res.unwrap();
                    assert_eq!(info.size as u64, n);
                    assert_eq!(&p[0xca..0xce], &u32::to_le_bytes(pitch));
                    assert_eq!(&p[0xce..0xd6], &n.to_le_bytes());
                    assert_eq!(&p[0xd6..0xde], &(n - 1).to_le_bytes());
                }
                None => assert_eq!(res, Err(NtStatus::INVALID_PARAMETER)),
            }
        }
    });
}

#[test]
fn legacy_segment_exports_use_fixed_layouts_without_a_stride_field() {
    with_adapter(|ctx| {
        ctx.adapter.bar1.physical_address = 0x3828_0000_0000;
        ctx.adapter.bar1.size = 32 << 30;
        for (kind, stride, flags, base) in [(2, 0x38usize, 0x30usize, 0usize), (5, 0x48, 0, 8)] {
            let mut header = [0u8; 0x20];
            assert_eq!(segment_query(ctx, kind, &mut header), 0);
            assert_eq!(&header[..4], &2u32.to_le_bytes());
            let mut table = [0x55u8; 0x98];
            header[8..16].copy_from_slice(&(table.as_mut_ptr() as usize).to_le_bytes());
            assert_eq!(segment_query(ctx, kind, &mut header), 0);
            assert_eq!(&header[0x10..0x14], &1u32.to_le_bytes());
            assert_eq!(table[flags], 0x91);
            assert_eq!(table[stride + flags], 0);
            assert_eq!(&table[base + 0x18..base + 0x1c], &[0; 4]);
            assert_eq!(&table[base + 0x20..base + 0x28], &[0x55; 8]);
            assert_eq!(&table[stride + base + 8..stride + base + 16], &[0; 8]);
            assert!(table[2 * stride..].iter().all(|&b| b == 0x55));
        }
    });
}

fn allocation_word(p: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes(p[offset..offset + 4].try_into().unwrap())
}

fn from_private(p: &mut [u8; 0x24a]) -> DxgkAllocationInfo {
    let mut info: DxgkAllocationInfo = unsafe { core::mem::zeroed() };
    info.p_private_driver_data = p.as_mut_ptr().cast();
    info.private_driver_data_size = p.len() as u32;
    info
}

fn round_trip_standard(ctx: &mut WddmAdapterContext, p: &mut [u8; 0x24a], preferred: u32) {
    assert_eq!(&p[0xce..0xd6], &[0; 8]);
    let mut info = from_private(p);
    unsafe { create_allocation_record(ctx, &mut info) }.unwrap();
    unsafe { release_allocation_record(ctx, info.h_allocation) };
    if allocation_word(p, 0x1e6) == 5 {
        // 1418d1665 overrides the masks. 1418cfbd0 still walks the
        // original preferred selector, which is local-only in type 5.
        assert_eq!(info.supported_read_segment_set, 1 << (preferred - 1));
        assert_eq!(info.supported_write_segment_set, 1 << (preferred - 1));
        assert_eq!(info.preferred_segment, if preferred == 1 { 0 } else { 2 });
    } else {
        assert_eq!(info.preferred_segment & 0x1f, preferred);
    }
    assert_eq!(&p[0xce..0xd6], &(info.size as u64).to_le_bytes());
}

#[test]
fn standard_formats_have_separate_encoding_and_bit_count() {
    for (format, bits, code) in [
        (33, 0, 0x20),
        (0x3149_5441, 0, 0x40),
        (0x3249_5441, 0, 0x3f),
        (0x3154_5844, 16, 0x10),
        (0x3454_5844, 32, 0x12),
        (0x3554_5844, 32, 0x12),
        (27, 0, 0x42),
        (0, 0, 0x42),
        (116, 128, 0x2d),
        (u32::MAX, 0, 0x42),
    ] {
        assert_eq!(
            nv_win_core::surface::standard_format(format),
            (bits, code),
            "format {format:x}"
        );
    }
}

#[test]
fn standard_linear_gdi_selects_width_and_pitch_before_creation() {
    with_adapter(|ctx| {
        for (subtype, fmt, height, pitch, rows, size, usage, dim, bytes, code) in [
            (2, 21, 9, 256, 9, 0, 0x8000_2200, 3, 4, 4),
            (5, 23, 9, 128, 9, 0, 0x8000_2200, 3, 2, 2),
            (7, 0, 1, 33, 1, 33, 0x8100_8000, 1, 1, 0),
            (7, 21, 9, 256, 12, 3072, 0x8100_8000, 3, 4, 4),
        ] {
            let mut data = [33, height, fmt, subtype, 0, 0xa5a5, 0, 0, 0, 0];
            let mut p = [0x77; 0x24a];
            assert_eq!(call_standard(ctx, 4, 0, &mut data, &mut p), 0);
            assert_eq!(data[5], pitch);
            for (offset, expected) in [
                (0x20, usage),
                (0x24, dim),
                (0x6a, rows),
                (0x6e, bytes),
                (0x10e, pitch),
                (0x72, 0x40),
                (0x76, 0x40),
                (0x7a, 0x40),
                (0x112, size),
                (0x116, 0),
                (0x11a, 0),
                (0x11e, code),
                (0x1ca, size),
                (0x122, if subtype == 7 { 9 } else { 8 }),
                (0x1e6, 4),
            ] {
                assert_eq!(
                    allocation_word(&p, offset),
                    expected,
                    "GDI {subtype}, {fmt}, +{offset:x}"
                );
            }
            assert_eq!(p[0x13] & 1, u8::from(subtype == 5));
            assert_eq!(p[0x17] & 1, 1);
            round_trip_standard(ctx, &mut p, 1);
        }
    });
}

#[test]
fn standard_shadow_and_staging_derive_size_from_pitch_and_rows() {
    with_adapter(|ctx| {
        for (kind, idx, rows) in [(2, 3, 16), (3, 2, 9)] {
            let mut data = [33, 9, 21, 0, 0, 0, 0, 0, 0, 0];
            let mut p = [0; 0x24a];
            assert_eq!(call_standard(ctx, kind, 0, &mut data, &mut p), 0);
            assert_eq!(data[idx], 256);
            assert_eq!(allocation_word(&p, 0x6a), rows);
            assert_eq!(&p[0x112..0x11e], &[0; 12]);
            assert_eq!(allocation_word(&p, 0x1ca), 0);
            round_trip_standard(ctx, &mut p, 1);
        }
    });
}

#[test]
fn standard_type_five_uses_wide_size_and_explicit_segment() {
    with_adapter(|ctx| {
        for id in [1, 2] {
            let mut p = [0x77; 0x24a];
            let mut data = [0x20000, 0, 0, id, 0, 0, 0, 0, 0, 0];
            assert_eq!(call_standard(ctx, 5, 0, &mut data, &mut p), 0);
            for (offset, expected) in [
                (0x20, 0),
                (0x24, 0),
                (0x28, 0),
                (0x30, 8),
                (0x34, 4),
                (0x38, 1),
                (0x3c, 0),
                (0x40, 0),
                (0x6a, 4096),
                (0x6e, 0),
                (0x7e, id),
                (0x10e, 32),
                (0x112, 0),
                (0x116, 0x20000),
                (0x11a, 0),
                (0x1e6, 5),
            ] {
                assert_eq!(allocation_word(&p, offset), expected, "+{offset:x}");
            }
            assert_eq!(p[0x16] & 4, 4);
            assert_eq!(p[0x17] & 1, 1);
            round_trip_standard(ctx, &mut p, id);
        }
    });
}

#[test]
fn rejected_formats_and_gdi_types_do_not_publish_success() {
    with_adapter(|ctx| {
        for (kind, fmt, subtype) in [
            (1, 33, 0),
            (2, 0, 0),
            (4, 27, 1),
            (4, 21, 6),
            (4, 21, 0),
            (4, 21, 8),
        ] {
            let mut p = [0x77; 0x24a];
            let mut data = [33, 9, fmt, subtype, 0, 888, 0, 0, 0, 0];
            assert_eq!(
                call_standard(ctx, kind, 0, &mut data, &mut p),
                NtStatus::INVALID_PARAMETER.raw()
            );
            assert_eq!(data[5], 888);
            assert_eq!(allocation_word(&p, 0x1e6), 0);
            assert_eq!(p[0x17] & 1, 0);
        }
    });
}

#[test]
fn successful_allocations_own_separate_usage_hints() {
    with_adapter(|ctx| {
        let mut a = private_allocation([1; 3]);
        let mut b = private_allocation([2; 3]);
        let mut ai = from_private(&mut a);
        let mut bi = from_private(&mut b);
        unsafe {
            create_allocation_record(ctx, &mut ai).unwrap();
            create_allocation_record(ctx, &mut bi).unwrap();
            for info in [&ai, &bi] {
                assert!(!info.p_allocation_usage_hint.is_null());
                assert_eq!(info.p_allocation_usage_hint as usize % 8, 0);
                let bytes =
                    core::slice::from_raw_parts(info.p_allocation_usage_hint.cast::<u8>(), 0x28);
                assert_eq!(bytes, &[0u8; 0x28]);
            }
            assert_ne!(ai.p_allocation_usage_hint, bi.p_allocation_usage_hint);
            release_allocation_record(ctx, ai.h_allocation);
            release_allocation_record(ctx, bi.h_allocation);
        }
    });
}

#[test]
fn allocation_batch_failure_releases_prefix_after_serialization() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let mut a = private_allocation([1; 3]);
        let mut b = private_allocation([2; 3]);
        b[6] = 0;
        let saved = b;
        let mut info = [from_private(&mut a), from_private(&mut b)];
        let mut batch: DxgkArgCreateAllocation = unsafe { core::mem::zeroed() };
        batch.num_allocations = 2;
        batch.p_allocation_info = info.as_mut_ptr();
        batch.flags = 1;
        assert_eq!(
            unsafe {
                dxgk_ddi_create_allocation(from_mut(ctx).cast(), from_mut(&mut batch).cast())
            },
            NtStatus::INVALID_PARAMETER.raw()
        );
        assert!(batch.h_resource.is_null());
        assert!(info[0].h_allocation.is_null());
        assert!(info[0].p_allocation_usage_hint.is_null());
        assert!(info[0].p_private_driver_data.is_null());
        assert_eq!(allocation_word(&a, 0x8a), 0x7810_0000);
        assert_eq!(allocation_word(&a, 0xce), info[0].size as u32);
        assert_eq!(b, saved);
        assert!(!info[1].p_private_driver_data.is_null());
    });
}

// Offline calls to the concrete layout constructed at 1418c1a74.
// The pitch may round up to 128 while the block grid remains 64-byte based.
#[test]
fn standard_2d_block_layout_matches_stock_height_dispatch() {
    with_adapter(|ctx| {
        for (width, height, format, shift, nx, ny, pitch, size) in [
            (33, 9, 21, 0, 3, 2, 256, 3072u64),
            (1920, 480, 21, 3, 120, 8, 7680, 3_932_160),
            (33, 512, 21, 4, 3, 4, 256, 98_304),
            (33, 513, 21, 4, 3, 5, 256, 122_880),
            (1920, 1080, 21, 4, 120, 9, 7680, 8_847_360),
            (4097, 513, 113, 4, 513, 5, 32896, 21_012_480),
            (16384, 16384, 116, 4, 4096, 128, 262144, 1u64 << 32),
        ] {
            for (kind, subtype, usage) in [
                (1, 0, 0x804),
                (4, 1, 0x8000_8011),
                (4, 3, 0x8000_0010),
                (4, 4, 0x8000_0010),
            ] {
                if kind == 4 && format == 116 {
                    continue;
                }
                let mut data = [width, height, format, subtype, 1, 0, 0, 0, 0, 0];
                let mut p = [0x99; 0x24a];
                assert_eq!(call_standard(ctx, kind, 0, &mut data, &mut p), 0);
                assert_eq!(allocation_word(&p, 0x11e) & 0x20000, 0x20000);
                assert_eq!(allocation_word(&p, 0x20), usage);
                assert_eq!(allocation_word(&p, 0x10e), pitch);
                assert_eq!(allocation_word(&p, 0x112), size as u32);
                assert_eq!(&p[0x146..0x14e], &size.to_le_bytes());
                for (i, expected) in [0, shift, 0, nx, ny, 1, 0, 0].into_iter().enumerate() {
                    assert_eq!(allocation_word(&p, 0x126 + 4 * i), expected);
                }
                if kind == 4 {
                    assert_eq!(data[5], 0);
                    assert_eq!([p[0x72], p[0x7a]], [3, 1]);
                }
                if size < 1u64 << 32 {
                    round_trip_standard(ctx, &mut p, 2);
                }
            }
        }
    });
}

#[test]
fn gdi_format_failure_can_follow_pitch_publication() {
    with_adapter(|ctx| {
        for (fmt, subtype, result, pitch) in [
            (26, 7, NtStatus::INVALID_PARAMETER.raw(), 128),
            (33, 7, 0, 33),
            (33, 2, NtStatus::INVALID_PARAMETER.raw(), 777),
            (26, 2, NtStatus::INVALID_PARAMETER.raw(), 128),
        ] {
            let mut p = [0x77; 0x24a];
            let mut data = [33, 1, fmt, subtype, 0, 777, 0, 0, 0, 0];
            assert_eq!(call_standard(ctx, 4, 0, &mut data, &mut p), result);
            assert_eq!(data[5], pitch);
            assert_eq!(p[0x17] & 1, u8::from(result == 0));
            assert_eq!(allocation_word(&p, 0x1e6), if result == 0 { 4 } else { 0 });
        }
    });
}

#[test]
fn standard_size_query_preserves_unrelated_fields() {
    with_adapter(|ctx| {
        let mut args = [4u64, 0, 0, 0x5555_5555_aaaa_aaaa, 0, 0x8888_8888_7777_7777];
        assert_eq!(
            unsafe {
                dxgk_ddi_get_standard_allocation_driver_data(
                    from_mut(ctx).cast(),
                    args.as_mut_ptr().cast(),
                )
            },
            0
        );
        assert_eq!(args[3], 0x5555_5555_0000_024a);
        assert_eq!(args[5], 0x8888_8888_7777_7777);
    });
}

#[test]
fn post_creation_serializes_unrounded_extent_and_normalized_selectors() {
    with_adapter(|ctx| {
        for wide in [true, false] {
            let mut p = private_allocation([8, 10, 8]);
            p[0x10..0x18].copy_from_slice(&(u64::from(wide) << 50).to_le_bytes());
            p[0x112..0x11e].fill(0);
            p[0x6a..0x6e].copy_from_slice(&11u32.to_le_bytes());
            p[0x10e..0x112].copy_from_slice(&128u32.to_le_bytes());
            let mut info = from_private(&mut p);
            unsafe { create_allocation_record(ctx, &mut info) }.unwrap();
            unsafe { release_allocation_record(ctx, info.h_allocation) };
            assert_eq!(info.size, 4096);
            assert_eq!(allocation_word(&p, 0x112), if wide { 0 } else { 1408 });
            assert_eq!(allocation_word(&p, 0x116), if wide { 1408 } else { 0 });
            assert_eq!(allocation_word(&p, 0x11a), 0);
            for seg in [0x72, 0x76, 0x7a] {
                assert_eq!(allocation_word(&p, seg), 2);
            }
            assert_eq!(allocation_word(&p, 0xce), 4096);
        }
    });
}

#[test]
fn layout_uses_packed_physical_pitch_and_preserves_generated_grid() {
    with_adapter(|ctx| {
        let mut p = [0u8; 0x24a];
        let mut data = [33, 9, 21, 60, 1, 0, 0, 0, 0, 0];
        assert_eq!(call_standard(ctx, 1, 0, &mut data, &mut p), 0);
        assert_eq!(allocation_word(&p, 0x10e), 256);
        let before = p;
        let mut info = from_private(&mut p);
        unsafe { create_allocation_record(ctx, &mut info) }.unwrap();
        unsafe { release_allocation_record(ctx, info.h_allocation) };
        assert_eq!(allocation_word(&p, 0x10e), 192);
        assert_eq!(allocation_word(&p, 0xca), 192);
        assert_eq!(&p[0x126..0x14e], &before[0x126..0x14e]);
    });
}

#[test]
fn recovery_counts_distinct_adapters_and_engines_without_consuming_them() {
    use nv_win_abi::wddm::{NVL_ESC_CLIENT_SIGNATURE, NVL_ESC_SIGNATURE, NVL_ESC_VERSION_1_2};
    let sample = |s: &mut RmServer, node: u32| {
        let mut packet = [0; 0x54];
        for (i, v) in [
            (0, NVL_ESC_SIGNATURE),
            (4, NVL_ESC_VERSION_1_2),
            (8, 0x54),
            (12, NVL_ESC_CLIENT_SIGNATURE),
            (16, 0x0100_002b),
            (48, u32::MAX),
            (52, node),
        ] {
            packet[i..i + 4].copy_from_slice(&v.to_le_bytes());
        }
        assert_eq!(s.dispatch_nvl_escape(None, &mut packet), Ok(84));
        [60, 64, 68, 72].map(|i| u32::from_le_bytes(packet[i..i + 4].try_into().unwrap()))
    };
    with_adapter(|ctx| {
        ctx.adapter.lifecycle = nv_win_core::gpu::AdapterLifecycle::Started;
        ctx.access.bind();
        let p = from_mut(ctx).cast();
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        let mut args = [1u32, 0, 0xabab];
        assert_eq!(
            unsafe { dxgk_ddi_reset_engine(p, args.as_mut_ptr().cast()) },
            0
        );
        assert_eq!(sample(&mut ctx.rm_server, 1), [0, 0, 10, 1]);
        assert_eq!(sample(&mut ctx.rm_server, 0), [0, 0, 10, 0]);
        assert_eq!(
            unsafe { dxgk_ddi_reset_hw_engine(p, args.as_mut_ptr().cast()) },
            NtStatus::UNSUCCESSFUL.raw()
        );
        assert_eq!(sample(&mut ctx.rm_server, 1), [0, 0, 10, 2]);
        assert_eq!(unsafe { dxgk_ddi_reset_from_timeout(p) }, 0);
        for _ in 0..2 {
            assert_eq!(sample(&mut ctx.rm_server, 1), [1, 0, 10, 2]);
        }
        assert_eq!(sample(&mut ctx.rm_server, 0), [1, 0, 10, 0]);
    });
    with_adapter(|ctx| assert_eq!(sample(&mut ctx.rm_server, 1), [0, 0, 10, 0]));
}

#[test]
fn collect_debug_info_rejects_absent_outer_arguments() {
    assert_eq!(
        unsafe { dxgk_ddi_collect_dbg_info(null_mut(), null_mut()) },
        NtStatus::UNSUCCESSFUL.raw()
    );
    with_adapter(|ctx| {
        assert_eq!(
            unsafe { dxgk_ddi_collect_dbg_info(from_mut(ctx).cast(), null_mut()) },
            NtStatus::UNSUCCESSFUL.raw()
        );
    });
}

#[test]
fn engine_reset_orders_physical_node_and_irql_and_preserves_rejected_outputs() {
    with_adapter(|ctx| {
        ctx.adapter.lifecycle = nv_win_core::gpu::AdapterLifecycle::Started;
        ctx.access.bind();
        let p = from_mut(ctx).cast();
        let nodes = nv_win_core::wddm_state::SCHEDULER_NODES;
        for (node, engine, irql, status) in [
            (nodes, 1, 2, NtStatus::NOT_SUPPORTED),
            (nodes, 0, 2, NtStatus::INVALID_PARAMETER),
            (0, 0, 2, NtStatus::UNSUCCESSFUL),
            (1, 1, 0, NtStatus::NOT_SUPPORTED),
            (u32::MAX, 0, 0, NtStatus::INVALID_PARAMETER),
        ] {
            let mut args = [node, engine, 0xaabb_ccdd];
            let before = args;
            crate::host::set_irql(irql);
            let legacy = unsafe { dxgk_ddi_reset_engine(p, args.as_mut_ptr().cast()) };
            let hw = unsafe { dxgk_ddi_reset_hw_engine(p, args.as_mut_ptr().cast()) };
            crate::host::set_irql(0);
            assert_eq!((legacy, hw, args), (status.raw(), status.raw(), before));
        }
    });
}

#[test]
fn diagnostics_sample_before_buffer_checks_and_only_publish_complete_records() {
    with_adapter(|ctx| {
        use nv_win_abi::wddm::{NVL_ESC_CLIENT_SIGNATURE, NVL_ESC_SIGNATURE, NVL_ESC_VERSION_1_2};
        let p = from_mut(ctx).cast();
        let mut b = [0xc5u8; 48];
        for length in [0usize, 31, 32, 48] {
            b.fill(0xc5);
            let ticks = 0x0102_0304_0506_0780u64 + length as u64;
            crate::host::set_ticks(ticks as i64);
            let mut args = [0x117usize, b.as_mut_ptr() as usize, length, 0];
            assert_eq!(
                unsafe { dxgk_ddi_collect_dbg_info(p, args.as_mut_ptr().cast()) },
                NtStatus::UNSUCCESSFUL.raw()
            );
            if length < 32 {
                assert_eq!(b, [0xc5; 48]);
            } else {
                assert_eq!(&b[..4], b"NVCD");
                assert_eq!(&b[20..28], &[0; 8]);
                assert_eq!(&b[length..], &[0xc5; 48][length..]);
            }
            let mut packet = [0; 0x54];
            for (i, v) in [
                (0, NVL_ESC_SIGNATURE),
                (4, NVL_ESC_VERSION_1_2),
                (8, 0x54),
                (12, NVL_ESC_CLIENT_SIGNATURE),
                (16, 0x0100_002b),
                (48, u32::MAX),
            ] {
                packet[i..i + 4].copy_from_slice(&v.to_le_bytes());
            }
            ctx.rm_server.recovery.clear();
            assert_eq!(ctx.rm_server.dispatch_nvl_escape(None, &mut packet), Ok(84));
            assert_eq!(&packet[76..84], &ticks.to_le_bytes());
        }
    });
}

#[derive(Default)]
struct InterruptTrace {
    delivered: usize,
    packets: std::vec::Vec<[u32; 6]>,
    dpcs: usize,
    fail_sync: bool,
}

unsafe extern "system" fn run_at_interrupt(
    handle: Handle,
    callback: unsafe extern "system" fn(Pvoid) -> u8,
    data: Pvoid,
    _message: u32,
    returned: *mut u8,
) -> NtStatusRaw {
    if unsafe { (*handle.cast::<InterruptTrace>()).fail_sync } {
        return NtStatus::UNSUCCESSFUL.raw();
    }
    unsafe { *returned = callback(data) };
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn capture_packet(handle: Handle, args: *mut DxgkArgCbNotifyInterruptData) {
    let p = unsafe { &*args };
    unsafe { &mut *handle.cast::<InterruptTrace>() }
        .packets
        .push([
            p.interrupt_type,
            p.submission_fence_id,
            p.node_ordinal,
            p.engine_ordinal,
            p._pad1,
            p.flags,
        ]);
}

unsafe extern "system" fn capture_dpc(handle: Handle) -> u8 {
    unsafe { (*handle.cast::<InterruptTrace>()).dpcs += 1 };
    1
}

fn set_trace(ctx: &mut WddmAdapterContext, trace: &mut InterruptTrace) {
    ctx.dxgk_interface.device_handle = from_mut(trace).cast();
    ctx.dxgk_interface.dxgk_cb_synchronize_execution = Some(run_at_interrupt);
    ctx.dxgk_interface.dxgk_cb_notify_interrupt = Some(capture_packet);
    ctx.dxgk_interface.dxgk_cb_queue_dpc = Some(capture_dpc);
}

fn submit_preempt(ctx: &mut WddmAdapterContext, node: u32, fence: u32) {
    let args = DxgkArgPreemptCommand {
        preemption_fence_id: fence,
        node_ordinal: node,
        engine_ordinal: 0,
        flags: 0,
    };
    assert_eq!(
        unsafe { dxgk_ddi_preempt_command(from_mut(ctx).cast(), &args) },
        0
    );
}

#[test]
fn preemption_is_acknowledged_once_and_cannot_retire_a_dma_submission() {
    // 621.01 140e2e7c0 / 140e2e4c0. On an idle lane, repeated or
    // stale requests cannot cause another interrupt. Notification
    // carries the last completed submission separately from the request.
    with_adapter(|ctx| {
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        for id in [0, 1, 1, 0, 2, 2] {
            submit_preempt(ctx, 2, id);
        }
        assert_eq!(trace.packets, [[2, 1, 0, 2, 0, 0], [2, 2, 0, 2, 0, 0]]);
        assert_eq!(trace.dpcs, 2);
        assert_eq!(ctx.wddm_state.last_completed_fence, 0);
    });
    with_adapter(|ctx| {
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        submit_preempt(ctx, 2, 1);
        submit_preempt(ctx, 0, 1);
        assert_eq!(trace.packets, [[2, 1, 0, 2, 0, 0], [2, 1, 0, 0, 0, 0]]);
        assert_eq!(trace.dpcs, 2);
    });
}

#[test]
fn failed_synchronization_preserves_request_and_resamples_completion() {
    with_adapter(|ctx| {
        let mut trace = InterruptTrace {
            fail_sync: true,
            ..Default::default()
        };
        set_trace(ctx, &mut trace);
        let i = gp_lane(2, 0).unwrap();
        ctx.lanes[i].submitted.store(48, Ordering::Release);
        ctx.lanes[i].completed.store(48, Ordering::Release);
        submit_preempt(ctx, 2, 6);
        assert_eq!(ctx.lanes[i].preemption.pending(), Some(6));
        assert_eq!(ctx.lanes[i].preemption.acknowledged(), 0);
        assert!(trace.packets.is_empty());
        trace.fail_sync = false;
        // Submit work between synchronize attempts. A preemption cannot
        // supply the missing DMA completion, including after a retry.
        ctx.lanes[i].submitted.store(49, Ordering::Release);
        assert!(!unsafe { service_preemption(ctx, i) });
        assert!(trace.packets.is_empty());
        // The synchronized high pass can now also confirm the pending
        // preemption after reporting the final DMA, before cleanup.
        emit_fence(ctx, 2, 49);
        assert!(!unsafe { service_preemption(ctx, i) });
        assert_eq!(ctx.lanes[i].preemption.pending(), None);
        assert_eq!(ctx.lanes[i].preemption.acknowledged(), 6);
        assert_eq!(trace.packets, [[1, 49, 2, 0, 0, 0], [2, 6, 49, 2, 0, 0]]);
        assert_eq!(trace.dpcs, 2);
    });
}

#[test]
fn queued_preemption_does_not_cross_lane_or_adapter_boundaries() {
    with_adapter(|ctx| {
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        let i = gp_lane(1, 0).unwrap();
        let other = gp_lane(1, 1).unwrap();
        ctx.lanes[i].queued.store(1, Ordering::Release);
        submit_preempt(ctx, 1, 6);
        ctx.lanes[other].preemption.request(9);
        assert!(unsafe { service_preemption(ctx, other) });
        assert_eq!(ctx.lanes[i].preemption.pending(), Some(6));
        assert_eq!(trace.packets, [[2, 9, 0, 1, 1, 0]]);
        ctx.lanes[i].queued.store(0, Ordering::Release);
        assert!(unsafe { service_preemption(ctx, i) });
        assert_eq!(trace.packets[1], [2, 6, 0, 1, 0, 0]);
        ctx.lanes[i].submitted.store(19, Ordering::Release);
        emit_fence(ctx, 1, 19);
        let mut query = DxgkArgQueryCurrentFence {
            node_ordinal: 1,
            engine_ordinal: 0,
            current_fence: 0,
        };
        assert_eq!(
            unsafe {
                dxgk_ddi_query_current_fence(from_mut(ctx).cast(), from_mut(&mut query).cast())
            },
            0
        );
        assert_eq!(query.current_fence, 19);
    });
    with_adapter(|ctx| {
        let mut query = DxgkArgQueryCurrentFence {
            node_ordinal: 1,
            engine_ordinal: 0,
            current_fence: u32::MAX,
        };
        assert_eq!(
            unsafe {
                dxgk_ddi_query_current_fence(from_mut(ctx).cast(), from_mut(&mut query).cast())
            },
            0
        );
        assert_eq!(query.current_fence, 0);
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        submit_preempt(ctx, 1, 6);
        assert_eq!(trace.packets, [[2, 6, 0, 1, 0, 0]]);
    });
}

fn enqueue_paging_fill(
    ctx: &mut WddmAdapterContext,
    c: &mut WddmContextWrapper,
    private: &mut [u8; paging::PRIVATE_SIZE],
    fence: u32,
) -> NtStatusRaw {
    ctx.access.bind();
    // VFIO 2472 DdiSubmitCommandVirtual WDLOG has the shape below.
    // The original bytes were absent, so exercise a synthetic GB202 fill.
    let mut page = PagingBytes([0; 1024]);
    let mut q = build_args(&mut page, private, c, 9);
    let mut allocation_data = private_allocation([2; 3]);
    allocation_data[0x6e] = 4;
    let a = registered_surface(ctx, &mut allocation_data);
    q.payload[0] = a as u64;
    q.payload[2] = 4096;
    q.payload[4] = 0x1_0040_0000;
    let status = build_paging_callback(ctx, &mut q);
    unsafe { release_allocation_record(ctx, a) };
    assert_eq!(status, 0);
    let size = q.p_dma_buffer as usize - page.0.as_ptr() as usize;
    assert_eq!(size, 84);
    let mut a: DxgkArgSubmitCommandVirtual = unsafe { core::mem::zeroed() };
    a.h_context = from_mut(c).cast();
    a.dma_buffer_virtual_address = q.dma_buffer_gpu_va;
    a.dma_buffer_size = size as u32;
    a.dma_buffer_private_data = private.as_mut_ptr().cast();
    a.dma_buffer_private_data_size = 0;
    a.submission_fence_id = fence;
    a.flags = 1;
    a.node_ordinal = c.node_ordinal;
    unsafe { dxgk_ddi_submit_command_virtual(from_mut(ctx).cast(), &a) }
}

#[test]
fn rejected_channel_releases_head_without_advancing_reported_fences() {
    // 140e3ad91, 140e3ae16 and 140e393cd. This intentionally removes
    // every channel. The guest dumps alone do not establish that cause.
    with_adapter(|ctx| {
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        ctx.hw_exec = unsafe { HwExecManager::alloc_uninit() };
        assert!(!ctx.hw_exec.is_null());
        let mut first = context(ctx);
        let mut paging = context(ctx);
        paging.handle += 1;
        paging.node_ordinal = 2;
        let mut first_private = [0u8; paging::PRIVATE_SIZE];
        let mut paging_private = [0u8; paging::PRIVATE_SIZE];
        assert_eq!(
            enqueue_paging_fill(ctx, &mut first, &mut first_private, 1),
            0
        );
        let index = gp_lane(2, 0).unwrap();
        ctx.lanes[index].submitted.store(48, Ordering::Release);
        ctx.lanes[index].completed.store(48, Ordering::Release);
        assert_eq!(
            enqueue_paging_fill(ctx, &mut paging, &mut paging_private, 49),
            0
        );
        assert_eq!(ctx.d3d_q_tail.load(Ordering::Acquire), 2);
        assert_eq!(ctx.d3d_q[1].pre_gp[0], 0x400000 | (21u64 << 42));
        ctx.gsp_lock.store(1, Ordering::Release);
        unsafe {
            service_deferred_submissions(ctx);
        }
        assert_eq!(ctx.d3d_q_head.load(Ordering::Acquire), 0);
        ctx.gsp_lock.store(0, Ordering::Release);
        unsafe {
            service_deferred_submissions(ctx);
        }
        unsafe { ExFreePoolWithTag(ctx.hw_exec.cast(), NVWIN_POOL_TAG) };
        ctx.hw_exec = null_mut();
        assert_eq!(ctx.d3d_q_head.load(Ordering::Acquire), 2);
        for (i, last) in [(0, 0), (index, 48)] {
            assert_eq!(ctx.lanes[i].queued.load(Ordering::Acquire), 0);
            assert_eq!(ctx.lanes[i].completed.load(Ordering::Acquire), last);
        }
        assert!(trace.packets.is_empty());
    });
}

#[test]
fn rejection_legacy_nonempty_work_cannot_self_complete() {
    with_adapter(|ctx| {
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        ctx.hw_exec = unsafe { HwExecManager::alloc_uninit() };
        assert!(!ctx.hw_exec.is_null());
        let mut first = context(ctx);
        let mut arg: DxgkArgSubmitCommand = unsafe { core::mem::zeroed() };
        arg.h_context = from_mut(&mut first).cast();
        arg.dma_buffer_virtual_address = 0x400000;
        arg.dma_buffer_size = 84;
        arg.dma_buffer_submission_end_offset = 84;
        arg.submission_fence_id = 1;
        // 140de23a0 suppresses the dispatcher's return status.
        assert_eq!(
            unsafe { dxgk_ddi_submit_command(from_mut(ctx).cast(), &arg) },
            0
        );
        unsafe {
            service_deferred_submissions(ctx);
        }
        unsafe { ExFreePoolWithTag(ctx.hw_exec.cast(), NVWIN_POOL_TAG) };
        ctx.hw_exec = null_mut();
        assert!(trace.packets.is_empty(), "{:?}", trace.packets);
        assert_eq!(ctx.lanes[0].completed.load(Ordering::Acquire), 0);
    });
}

#[test]
fn rejection_preempt_respects_adapter_fifo_across_nodes() {
    with_adapter(|ctx| {
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        ctx.hw_exec = unsafe { HwExecManager::alloc_uninit() };
        assert!(!ctx.hw_exec.is_null());
        let mut first = context(ctx);
        let mut private = [0u8; paging::PRIVATE_SIZE];
        assert_eq!(enqueue_paging_fill(ctx, &mut first, &mut private, 1), 0);
        submit_preempt(ctx, 2, 7);
        ctx.gsp_lock.store(1, Ordering::Release);
        unsafe {
            service_deferred_submissions(ctx);
        }
        let premature = trace.packets.clone();
        ctx.gsp_lock.store(0, Ordering::Release);
        unsafe {
            service_deferred_submissions(ctx);
        }
        unsafe { ExFreePoolWithTag(ctx.hw_exec.cast(), NVWIN_POOL_TAG) };
        ctx.hw_exec = null_mut();
        assert!(premature.is_empty(), "{premature:?}");
        assert_eq!(ctx.d3d_q_head.load(Ordering::Acquire), 2);
        assert_eq!(trace.packets, [[2, 7, 0, 2, 0, 0]]);
        assert_eq!(trace.dpcs, 1);
    });
}

#[test]
fn queue_pressure_cannot_take_a_paging_batch_or_replace_preemption() {
    with_adapter(|ctx| {
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        ctx.hw_exec = unsafe { HwExecManager::alloc_uninit() };
        assert!(!ctx.hw_exec.is_null());
        let mut c = context(ctx);
        let mut private = [0u8; paging::PRIVATE_SIZE];
        ctx.d3d_q_tail
            .store(scheduler::DISPATCH_SLOTS as u32, Ordering::Release);
        assert_eq!(
            enqueue_paging_fill(ctx, &mut c, &mut private, 1),
            NtStatus::NO_MEMORY.raw()
        );
        submit_preempt(ctx, 2, 7);
        assert_eq!(ctx.lanes[16].preemption.pending(), None);
        assert_eq!(ctx.gp_sequences, [0; GP_LANES]);
        assert_eq!(ctx.tracking[0].outstanding(), 0);
        assert_eq!(
            ctx.d3d_q_tail.load(Ordering::Acquire),
            scheduler::DISPATCH_SLOTS as u32
        );
        // The first request did not steal the submitted private slice.
        ctx.d3d_q_head
            .store(scheduler::DISPATCH_SLOTS as u32, Ordering::Release);
        let mut a: DxgkArgSubmitCommandVirtual = unsafe { core::mem::zeroed() };
        a.h_context = from_mut(&mut c).cast();
        a.dma_buffer_virtual_address = 0x400000;
        a.dma_buffer_size = 84;
        a.dma_buffer_private_data = private.as_mut_ptr().cast();
        a.submission_fence_id = 1;
        a.flags = 1;
        assert_eq!(
            unsafe { dxgk_ddi_submit_command_virtual(from_mut(ctx).cast(), &a) },
            0
        );
        assert_eq!(ctx.d3d_q[0].sequence, 1);
        assert_eq!(ctx.tracking[0].outstanding(), 1);
        unsafe {
            service_deferred_submissions(ctx);
        }
        unsafe { ExFreePoolWithTag(ctx.hw_exec.cast(), NVWIN_POOL_TAG) };
        ctx.hw_exec = null_mut();
        assert_eq!(ctx.tracking[0].outstanding(), 0);
        assert!(trace.packets.is_empty());
    });
}

#[test]
fn tracking_requires_a_real_observed_record_after_a_fence_gap() {
    with_adapter(|ctx| {
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        ctx.hw_exec = unsafe { HwExecManager::alloc_uninit() };
        assert!(!ctx.hw_exec.is_null());
        let mut sem = 48u64;
        let mut c = context(ctx);
        let mut private = [0u8; paging::PRIVATE_SIZE];
        let lane = 0;
        ctx.lanes[lane].submitted.store(48, Ordering::Release);
        ctx.lanes[lane].completed.store(48, Ordering::Release);
        assert_eq!(enqueue_paging_fill(ctx, &mut c, &mut private, 49), 0);
        unsafe {
            service_deferred_submissions(ctx);
        }
        assert_eq!(ctx.tracking[lane].outstanding(), 0);
        let ch = unsafe { &mut (*ctx.hw_exec).channels[0] };
        ch.context_handle = c.handle;
        ch.in_use = true;
        ch.ready = true;
        ch.submitted_fence.store(57, Ordering::Release);
        ch.notified_fence.store(48, Ordering::Release);
        ch.stall_fence.store(57, Ordering::Release);
        ch.sem_cpu_va
            .store(from_mut(&mut sem) as u64, Ordering::Release);
        // A synthetic in-flight record represents a later publication.
        let ticket = accept_submission(
            &ctx.lanes[lane],
            &mut ctx.tracking[lane],
            2,
            57,
            c.handle,
            true,
        );
        ctx.tracking[lane].record(ticket).unwrap().issued = true;
        unsafe {
            service_deferred_submissions(ctx);
        }
        assert!(trace.packets.is_empty());
        assert_eq!(ctx.lanes[lane].completed.load(Ordering::Acquire), 48);
        // Synchronization fails once after the hardware observation.
        trace.fail_sync = true;
        unsafe {
            (*ctx.hw_exec).channels[0]
                .notified_fence
                .store(57, Ordering::Release);
        }
        unsafe {
            service_deferred_submissions(ctx);
        }
        // Failed entry must leave the observed record available. The
        // former last-fence path freed this slot before synchronization.
        assert_eq!(ctx.tracking[lane].outstanding(), 1);
        assert!(ctx.tracking[lane].record(ticket).unwrap().finished);
        assert!(trace.packets.is_empty());
        trace.fail_sync = false;
        unsafe {
            service_deferred_submissions(ctx);
        }
        unsafe {
            service_deferred_submissions(ctx);
        }
        unsafe { ExFreePoolWithTag(ctx.hw_exec.cast(), NVWIN_POOL_TAG) };
        ctx.hw_exec = null_mut();
        assert_eq!(ctx.tracking[lane].outstanding(), 0);
        assert_eq!(trace.packets, [[1, 57, 0, 0, 0, 0]]);
        assert_eq!(trace.dpcs, 1);
    });
}

#[test]
fn tracking_withdrawn_context_cannot_reach_a_replacement_channel() {
    with_adapter(|ctx| {
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        ctx.hw_exec = unsafe { HwExecManager::alloc_uninit() };
        assert!(!ctx.hw_exec.is_null());
        let mut c = context(ctx);
        let mut private = [0u8; paging::PRIVATE_SIZE];
        assert_eq!(enqueue_paging_fill(ctx, &mut c, &mut private, 1), 0);
        let ch = unsafe { &mut (*ctx.hw_exec).channels[0] };
        ch.context_handle = c.handle;
        ch.in_use = true;
        ch.ready = true;
        // Binding exists but ring storage is not available yet.
        unsafe {
            service_deferred_submissions(ctx);
        }
        assert_eq!(ctx.d3d_q_head.load(Ordering::Acquire), 0);
        assert_eq!(ctx.tracking[0].outstanding(), 1);
        ctx.tracking[0].withdraw(c.handle);
        unsafe {
            service_deferred_submissions(ctx);
        }
        unsafe { ExFreePoolWithTag(ctx.hw_exec.cast(), NVWIN_POOL_TAG) };
        ctx.hw_exec = null_mut();
        assert_eq!(ctx.d3d_q_head.load(Ordering::Acquire), 1);
        assert_eq!(ctx.tracking[0].outstanding(), 0);
        assert_eq!(ctx.lanes[0].completed.load(Ordering::Acquire), 0);
        assert!(trace.packets.is_empty());
    });
}

#[test]
fn synchronized_notification_requires_the_observed_record() {
    with_adapter(|ctx| {
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        ctx.lanes[0].completed.store(48, Ordering::Release);
        let t = stage_completion(ctx, 0, 49, false);
        stage_completion(ctx, 0, 57, true);
        run_completion(ctx, 0);
        assert!(trace.packets.is_empty());
        assert_eq!(ctx.lanes[0].completed.load(Ordering::Acquire), 48);
        trace.fail_sync = true;
        ctx.tracking[0].record(t).unwrap().finished = true;
        run_completion(ctx, 0);
        let high = ctx.tracking[0].cursors();
        assert_eq!((high.processed, high.cleaned, high.outstanding), (0, 0, 2));
        assert!(!ctx.dpc.pending());
        assert!(ctx.tracking[0].record(t).unwrap().private_present);
        assert!(trace.packets.is_empty());
        trace.fail_sync = false;
        run_completion(ctx, 0);
        run_completion(ctx, 0);
        assert_eq!(trace.packets, [[1, 49, 0, 0, 0, 0], [1, 57, 0, 0, 0, 0]]);
        assert_eq!(trace.dpcs, 1);
        assert_eq!(ctx.tracking[0].outstanding(), 0);
    });
}

#[test]
fn dispatcher_wrap_does_not_reactivate_an_overwritten_request() {
    with_adapter(|ctx| {
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        ctx.hw_exec = unsafe { HwExecManager::alloc_uninit() };
        assert!(!ctx.hw_exec.is_null());
        ctx.d3d_q_head.store(u32::MAX, Ordering::Release);
        ctx.d3d_q_tail.store(u32::MAX, Ordering::Release);
        let mut c = context(ctx);
        let mut private = [0u8; paging::PRIVATE_SIZE];
        assert_eq!(enqueue_paging_fill(ctx, &mut c, &mut private, 1), 0);
        submit_preempt(ctx, 2, 6);
        let args = DxgkArgPreemptCommand {
            preemption_fence_id: 7,
            node_ordinal: 2,
            engine_ordinal: 0,
            flags: 3,
        };
        assert_eq!(
            unsafe { dxgk_ddi_preempt_command(from_mut(ctx).cast(), &args) },
            0
        );
        assert_eq!(ctx.d3d_q_tail.load(Ordering::Acquire), 2);
        assert_eq!(ctx.d3d_q[0].fence_id, 6);
        assert_eq!(ctx.d3d_q[1].preempt_flags, 3);
        assert_eq!(ctx.lanes[16].preemption.pending(), Some(7));
        assert!(!unsafe { service_preemption(ctx, 16) });
        assert!(trace.packets.is_empty());
        unsafe {
            service_deferred_submissions(ctx);
        }
        unsafe { ExFreePoolWithTag(ctx.hw_exec.cast(), NVWIN_POOL_TAG) };
        ctx.hw_exec = null_mut();
        assert_eq!(ctx.d3d_q_head.load(Ordering::Acquire), 2);
        assert_eq!(trace.packets, [[2, 7, 0, 2, 0, 0]]);
        assert_eq!(trace.dpcs, 1);
    });
}

#[test]
fn legacy_channel_without_ring_storage_cannot_report_an_observation() {
    with_adapter(|ctx| {
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        ctx.hw_exec = unsafe { HwExecManager::alloc_uninit() };
        assert!(!ctx.hw_exec.is_null());
        let mut c = context(ctx);
        let ch = unsafe { &mut (*ctx.hw_exec).channels[0] };
        ch.in_use = true;
        ch.ready = true;
        ch.context_handle = c.handle;
        let mut arg: DxgkArgSubmitCommand = unsafe { core::mem::zeroed() };
        arg.h_context = from_mut(&mut c).cast();
        arg.dma_buffer_virtual_address = 0x400000;
        arg.dma_buffer_size = 84;
        arg.dma_buffer_submission_end_offset = 84;
        arg.submission_fence_id = 1;
        assert_eq!(
            unsafe { dxgk_ddi_submit_command(from_mut(ctx).cast(), &arg) },
            0
        );
        assert_eq!(ctx.d3d_q_tail.load(Ordering::Acquire), 1);
        assert_eq!(ctx.d3d_q_head.load(Ordering::Acquire), 0);
        unsafe { ExFreePoolWithTag(ctx.hw_exec.cast(), NVWIN_POOL_TAG) };
        ctx.hw_exec = null_mut();
        assert!(trace.packets.is_empty(), "{:?}", trace.packets);
        assert_eq!(ctx.lanes[0].completed.load(Ordering::Acquire), 0);
    });
}

#[test]
fn physical_caps_preserve_storage_and_report_the_actual_paging_mode() {
    // 621.01 14195259f..269a, single member, WDDM 2.6. Firmware and
    // GSP are absent. Exercise all byte stores and guard the tail.
    with_adapter(|ctx| {
        let handle = 0x12345678abcdu64;
        ctx.dxgk_interface.device_handle = handle as Handle;
        for fill in [0, 1, 8, 0xaa, 0xff] {
            let mut out = [fill; 32];
            assert_eq!(segment_query(ctx, 15, &mut out), 0);
            let mut expected = [fill; 32];
            expected[..2].copy_from_slice(&9u16.to_le_bytes());
            expected[2..4].copy_from_slice(&5u16.to_le_bytes());
            expected[8..16].copy_from_slice(&handle.to_le_bytes());
            expected[16] = (fill & !1) | 6;
            assert_eq!(out, expected);
        }
    });
}

#[test]
fn physical_caps_only_write_the_conditional_vpr_dword_on_success() {
    with_adapter(|ctx| {
        let mut out = [0x51; 32];
        ctx.vpr_setting = 1;
        assert_eq!(
            segment_query(ctx, 15, &mut out[..23]),
            NtStatus::INVALID_PARAMETER.raw()
        );
        assert_eq!(out, [0x51; 32]);
        assert_eq!(segment_query(ctx, 15, &mut out), 0);
        assert_eq!(&out[16..24], &[0x5e, 0x51, 0x51, 0x51, 5, 0, 0, 0]);
        assert_eq!(&out[24..], [0x51; 8]);
        ctx.vpr_setting = 2;
        out.fill(0x51);
        assert_eq!(segment_query(ctx, 15, &mut out[..20]), 0);
        assert_eq!(
            &out[16..24],
            &[0x56, 0x51, 0x51, 0x51, 0x51, 0x51, 0x51, 0x51]
        );
        let mut member = 1u32;
        let mut q: DxgkArgQueryAdapterInfo = unsafe { core::mem::zeroed() };
        q.r#type = 15;
        q.input_data = from_mut(&mut member).cast();
        q.input_data_size = 4;
        q.output_data = out.as_mut_ptr().cast();
        q.output_data_size = 32;
        out.fill(0x99);
        assert_eq!(
            unsafe { dxgk_ddi_query_adapter_info(from_mut(ctx).cast(), &mut q) },
            NtStatus::INVALID_PARAMETER.raw()
        );
        q.input_data = null_mut();
        assert_eq!(
            unsafe { dxgk_ddi_query_adapter_info(from_mut(ctx).cast(), &mut q) },
            NtStatus::INVALID_PARAMETER.raw()
        );
        assert_eq!(out, [0x99; 32]);
    });
}

fn context_info_example(flags: u32, expected: u32) {
    with_adapter(move |ctx| {
        ctx.platform.os.build = 26300;
        ctx.preemption_caps.bits = (1 << 0x2d) | (1 << 0x32);
        let mut dev = WddmDeviceWrapper {
            opens: allocation::Device::new(0),
            adapter: from_mut(ctx),
            handle: ctx.wddm_state.create_device(0).unwrap(),
        };
        let mut arg: DxgkArgCreateContext = unsafe { core::mem::zeroed() };
        arg.flags = flags;
        arg.node_ordinal = if flags & 1 != 0 { 2 } else { 0 };
        arg.engine_affinity = 1;
        let result = unsafe { dxgk_ddi_create_context(from_mut(&mut dev).cast(), &mut arg) };
        assert_eq!(result, 0);
        assert!(!arg.h_context.is_null());
        let size = arg.context_info.dma_buffer_private_data_size;
        assert_eq!(unsafe { dxgk_ddi_destroy_context(arg.h_context) }, 0);
        assert_eq!(size, expected);
    });
}

#[test]
fn system_context_reserves_the_paging_private_block() {
    context_info_example(1, paging::PRIVATE_SIZE as u32);
}

#[test]
fn non_system_context_uses_the_same_build_specific_private_size() {
    context_info_example(4, 0x1190);
}

fn ordinary_payload() -> [u8; 0xdf5] {
    let mut p = [0u8; 0xdf5];
    p[..4].copy_from_slice(&0x4e56_4441u32.to_le_bytes());
    p[6] = 1;
    p[8..12].copy_from_slice(&0xdf5u32.to_le_bytes());
    p[0x0c..0x10].copy_from_slice(&0x4e56_4458u32.to_le_bytes());
    p[0x10] = 2;
    p[0x14] = 8;
    p[0x20] = 1;
    p[0xd6f..0xdc2].fill(0xa5);
    p[0xdc1] = 0;
    p
}

#[test]
fn private_creation_never_manufactures_channel_identifiers() {
    with_adapter(|ctx| {
        let mut dev = WddmDeviceWrapper {
            opens: allocation::Device::new(0),
            adapter: from_mut(ctx),
            handle: ctx.wddm_state.create_device(0).unwrap(),
        };
        let mut arg: DxgkArgCreateContext = unsafe { core::mem::zeroed() };
        let mut data = ordinary_payload();
        arg.engine_affinity = 1;
        arg.flags = 4;
        arg.private_driver_data = data.as_mut_ptr().cast();
        arg.private_driver_data_size = data.len() as u32;
        arg.context_info.paging_companion_node_id = 0xabcdef01;
        arg.context_info.reserved = 0x11223344;
        arg.context_info.caps = 0x100;
        let result = unsafe { dxgk_ddi_create_context(from_mut(&mut dev).cast(), &mut arg) };
        assert_eq!(result, 0);
        assert_eq!(unsafe { dxgk_ddi_destroy_context(arg.h_context) }, 0);
        let mut expected = ordinary_payload();
        expected[0xd70..0xd98].fill(0);
        expected[0xd80..0xd84].copy_from_slice(&1u32.to_le_bytes());
        expected[0xd90..0xd98].copy_from_slice(&0x0000_00ff_f900_0000u64.to_le_bytes());
        // 0xd98..0xdac is preserved untouched by 1418d9f30.
        expected[0xdac..0xdb0].copy_from_slice(&0x8000u32.to_le_bytes());
        expected[0xdb0..0xdb4].fill(0xff);
        expected[0xdb4..0xdc1].fill(0);
        assert_eq!(&data[0xd6f..0xdc2], &expected[0xd6f..0xdc2]);
        assert_eq!(arg.context_info.paging_companion_node_id, 0xabcdef01);
        assert_eq!(arg.context_info.reserved, 0x11223344);
        assert_eq!(arg.context_info.caps, 0x101);
    });
}

#[test]
fn context_shape_fails_before_publishing_a_handle_or_channel() {
    with_adapter(|ctx| {
        let mut dev = WddmDeviceWrapper {
            opens: allocation::Device::new(0),
            adapter: from_mut(ctx),
            handle: ctx.wddm_state.create_device(0).unwrap(),
        };
        for (n, offset, value) in [
            (0xdb4usize, 0x10, 2),
            (0xdf5, 6, 2),
            (0xdf5, 0x10, 1),
            (0xdf5, 0xdf1, 3),
        ] {
            let mut arg: DxgkArgCreateContext = unsafe { core::mem::zeroed() };
            let mut data = ordinary_payload();
            data[offset] = value;
            let before = data;
            arg.engine_affinity = 1;
            arg.flags = 4;
            arg.private_driver_data = data.as_mut_ptr().cast();
            arg.private_driver_data_size = n as u32;
            let result = unsafe { dxgk_ddi_create_context(from_mut(&mut dev).cast(), &mut arg) };
            if result == 0 {
                unsafe { dxgk_ddi_destroy_context(arg.h_context) };
            }
            assert_eq!(result, NtStatus::NO_MEMORY.raw());
            assert!(arg.h_context.is_null());
            assert_eq!(data, before);
        }
    });
}

#[test]
fn private_context_capability_choice_belongs_to_the_device() {
    with_adapter(|ctx| {
        for first in [false, true] {
            let mut dev = WddmDeviceWrapper {
                opens: allocation::Device::new(0),
                adapter: from_mut(ctx),
                handle: ctx.wddm_state.create_device(0).unwrap(),
            };
            for b in [first, first, !first, first] {
                let mut arg: DxgkArgCreateContext = unsafe { core::mem::zeroed() };
                let mut data = ordinary_payload();
                data[0x15] = if b { 0x40 } else { 0 };
                let before = data;
                arg.engine_affinity = 1;
                arg.flags = 4;
                arg.private_driver_data = data.as_mut_ptr().cast();
                arg.private_driver_data_size = data.len() as u32;
                arg.context_info.caps = 0x80;
                let result =
                    unsafe { dxgk_ddi_create_context(from_mut(&mut dev).cast(), &mut arg) };
                if result == 0 {
                    assert_eq!(unsafe { dxgk_ddi_destroy_context(arg.h_context) }, 0);
                }
                if b == first {
                    assert_eq!(result, 0);
                } else {
                    assert_eq!(result, NtStatus::NO_MEMORY.raw());
                    assert!(arg.h_context.is_null());
                    assert_eq!(data, before);
                }
                assert_eq!(arg.context_info.caps, 0x81 | (u32::from(first) << 1));
            }
            let _ = ctx.wddm_state.destroy_device(dev.handle);
        }
    });
}

#[test]
fn ordinary_virtual_addressing_preserves_dma_capacity_and_clears_lists() {
    with_adapter(|ctx| {
        let mut dev = WddmDeviceWrapper {
            opens: allocation::Device::new(0),
            adapter: from_mut(ctx),
            handle: ctx.wddm_state.create_device(0).unwrap(),
        };
        for (requested, expected) in [
            (0, 0x3000),
            (1, 1),
            (0x2fff, 0x2fff),
            (0x3000, 0x3000),
            (0x3001u32, 0x3000),
        ] {
            let mut arg: DxgkArgCreateContext = unsafe { core::mem::zeroed() };
            let mut data = ordinary_payload();
            data[0x24..0x28].copy_from_slice(&requested.to_le_bytes());
            data[0x28..0x30].fill(7);
            arg.flags = 4;
            arg.engine_affinity = 1;
            arg.private_driver_data = data.as_mut_ptr().cast();
            arg.private_driver_data_size = data.len() as u32;
            let status = unsafe { dxgk_ddi_create_context(from_mut(&mut dev).cast(), &mut arg) };
            assert_eq!(status, 0);
            assert_eq!(unsafe { dxgk_ddi_destroy_context(arg.h_context) }, 0);
            let out = arg.context_info;
            assert_eq!(
                (out.dma_buffer_size, out.dma_buffer_segment_set),
                (expected, 1)
            );
            assert_eq!(
                (out.allocation_list_size, out.patch_location_list_size),
                (0, 0)
            );
        }
    });
}

#[test]
fn context_dispatch_rejection_keeps_the_callers_handle() {
    with_adapter(|ctx| {
        let mut dev = WddmDeviceWrapper {
            opens: allocation::Device::new(0),
            adapter: from_mut(ctx),
            handle: ctx.wddm_state.create_device(0).unwrap(),
        };
        for (node, flags) in [(0, 0x10), (9, 4), (u32::MAX, 4)] {
            let mut arg: DxgkArgCreateContext = unsafe { core::mem::zeroed() };
            arg.node_ordinal = node;
            arg.flags = flags;
            arg.engine_affinity = 1;
            let original = from_mut(&mut dev).cast();
            arg.h_context = original;
            let result = unsafe { dxgk_ddi_create_context(original, &mut arg) };
            if result == 0 {
                unsafe { dxgk_ddi_destroy_context(arg.h_context) };
            }
            assert_eq!(result, NtStatus::NO_MEMORY.raw());
            assert_eq!(arg.h_context, original);
        }
    });
}

#[test]
fn system_context_uses_physical_not_logical_ownership() {
    with_adapter(|ctx| {
        let mut dev = WddmDeviceWrapper {
            opens: allocation::Device::new(0),
            adapter: from_mut(ctx),
            handle: ctx.wddm_state.create_device(0).unwrap(),
        };
        let mut contexts = [core::ptr::null_mut(); 2];
        for node in [0usize, 1] {
            let mut arg: DxgkArgCreateContext = unsafe { core::mem::zeroed() };
            arg.node_ordinal = node as u32;
            arg.flags = 5;
            arg.engine_affinity = 1;
            assert_eq!(
                unsafe { dxgk_ddi_create_context(from_mut(&mut dev).cast(), &mut arg) },
                0
            );
            let c = unsafe { &*arg.h_context.cast::<WddmContextWrapper>() };
            assert_eq!(ctx.wddm_state.system_context(), Some(c.handle));
            assert_eq!(ctx.wddm_state.context_count(), node as u32 + 1);
            contexts[node] = arg.h_context;
        }
        for c in contexts {
            assert_eq!(unsafe { dxgk_ddi_destroy_context(c) }, 0);
            assert_eq!(ctx.wddm_state.system_context(), None);
        }
        assert_eq!(ctx.wddm_state.context_count(), 0);
    });
}

#[test]
fn ordinary_context_honors_legacy_build_and_unmodified_caps() {
    with_adapter(|ctx| {
        let mut dev = WddmDeviceWrapper {
            opens: allocation::Device::new(0),
            adapter: from_mut(ctx),
            handle: ctx.wddm_state.create_device(0).unwrap(),
        };
        ctx.platform.os.build = 0x4501;
        let mut arg: DxgkArgCreateContext = unsafe { core::mem::zeroed() };
        arg.flags = 5;
        arg.engine_affinity = 1;
        arg.context_info.caps = 0x8002;
        assert_eq!(
            unsafe { dxgk_ddi_create_context(from_mut(&mut dev).cast(), &mut arg) },
            0
        );
        assert_eq!(unsafe { dxgk_ddi_destroy_context(arg.h_context) }, 0);
        assert_eq!(arg.context_info.dma_buffer_private_data_size, 0x1198);
        assert_eq!(arg.context_info.caps, 0x8003);
    });
}

#[test]
fn ordinary_private_peer_lookup_is_independent_of_group_mode() {
    with_adapter(|ctx| {
        let device = ctx.wddm_state.create_device(0).unwrap();
        let other = ctx.wddm_state.create_device(0).unwrap();
        let mut dev = WddmDeviceWrapper {
            opens: allocation::Device::new(0),
            adapter: from_mut(ctx),
            handle: device,
        };
        let request = |dev: &mut WddmDeviceWrapper, node: u32, name: u32, peer: Option<u32>| {
            let mut arg: DxgkArgCreateContext = unsafe { core::mem::zeroed() };
            let mut data = ordinary_payload();
            data[0x20..0x24].copy_from_slice(&name.to_le_bytes());
            if let Some(wanted) = peer {
                data[0x15] |= 0x80;
                data[0xd54..0xd58].copy_from_slice(&wanted.to_le_bytes());
            }
            arg.engine_affinity = 1;
            arg.flags = 4;
            arg.node_ordinal = node;
            arg.private_driver_data = data.as_mut_ptr().cast();
            arg.private_driver_data_size = data.len() as u32;
            let before = data;
            let result = unsafe { dxgk_ddi_create_context(from_mut(dev).cast(), &mut arg) };
            if result == 0 {
                assert!(!arg.h_context.is_null());
                Some(arg.h_context)
            } else {
                assert_eq!(result, NtStatus::NO_MEMORY.raw());
                assert!(arg.h_context.is_null());
                assert_eq!(before, data);
                None
            }
        };
        let release = |c| assert_eq!(unsafe { dxgk_ddi_destroy_context(c) }, 0);
        assert!(request(&mut dev, 0, 2, Some(10)).is_none());
        let first = request(&mut dev, 0, 10, None).unwrap();
        dev.handle = other;
        assert!(request(&mut dev, 0, 2, Some(10)).is_none());
        dev.handle = device;
        assert!(request(&mut dev, 1, 2, Some(10)).is_none());
        release(request(&mut dev, 0, 2, Some(10)).unwrap());
        let second = request(&mut dev, 0, 10, None).unwrap();
        assert!(request(&mut dev, 0, 2, Some(10)).is_none());
        release(second);
        release(request(&mut dev, 0, 2, Some(10)).unwrap());
        release(first);
        assert!(request(&mut dev, 0, 2, Some(10)).is_none());
        assert_eq!(ctx.wddm_state.context_count(), 0);
    });
}

#[test]
fn private_role_and_source_rejections_do_not_publish_or_latch() {
    with_adapter(|ctx| {
        let mut dev = WddmDeviceWrapper {
            opens: allocation::Device::new(0),
            adapter: from_mut(ctx),
            handle: ctx.wddm_state.create_device(0).unwrap(),
        };
        for (at, value) in [(0x18, 8), (0x18, 16), (0xd64, 2), (0x14, 2), (0x14, 0)] {
            let mut arg: DxgkArgCreateContext = unsafe { core::mem::zeroed() };
            let mut data = ordinary_payload();
            data[at] = value;
            let before = data;
            arg.engine_affinity = 1;
            arg.flags = 4;
            arg.private_driver_data = data.as_mut_ptr().cast();
            arg.private_driver_data_size = data.len() as u32;
            arg.context_info.caps = 0x82;
            let result = unsafe { dxgk_ddi_create_context(from_mut(&mut dev).cast(), &mut arg) };
            if result == 0 {
                unsafe { dxgk_ddi_destroy_context(arg.h_context) };
            }
            assert_eq!(result, NtStatus::NO_MEMORY.raw());
            assert!(arg.h_context.is_null());
            assert_eq!(arg.context_info.caps, 0x82);
            assert_eq!(ctx.wddm_state.context_count(), 0);
            assert_eq!(data, before);
        }
        assert!(ctx.wddm_state.select_context_cap(dev.handle, true));
    });
}

#[test]
fn reset_rejects_an_accepted_but_unissued_paging_record() {
    // 140e36ea8 and 140e37613 reject the same outstanding record
    // before the mapped-progress and group recovery phases.
    with_adapter(|ctx| {
        ctx.adapter.lifecycle = nv_win_core::gpu::AdapterLifecycle::Started;
        ctx.access.bind();
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        ctx.hw_exec = unsafe { HwExecManager::alloc_uninit() };
        assert!(!ctx.hw_exec.is_null());
        let mut c = context(ctx);
        c.node_ordinal = 2;
        let mut private = [0u8; paging::PRIVATE_SIZE];
        ctx.lanes[16].completed.store(48, Ordering::Release);
        ctx.lanes[16].submitted.store(48, Ordering::Release);
        crate::host::set_ticks(12345);
        assert_eq!(enqueue_paging_fill(ctx, &mut c, &mut private, 49), 0);
        ctx.lanes[16].preemption.request(6);
        let mut arg = [2u32, 0, 0xa5a5a5a5];
        let result =
            unsafe { dxgk_ddi_reset_engine(from_mut(ctx).cast(), arg.as_mut_ptr().cast()) };
        let result_tuple = (
            result,
            arg[2],
            ctx.lanes[16].completed.load(Ordering::Acquire),
            ctx.lanes[16].preemption.pending(),
        );
        unsafe { ExFreePoolWithTag(ctx.hw_exec.cast(), NVWIN_POOL_TAG) };
        ctx.hw_exec = null_mut();
        assert_eq!(
            result_tuple,
            (NtStatus::NOT_SUPPORTED.raw(), 0xa5a5a5a5, 48, Some(6))
        );
        assert_eq!(ctx.tracking[16].outstanding(), 1);
        assert_eq!(ctx.d3d_q_head.load(Ordering::Acquire), 0);
        assert!(trace.packets.is_empty());
    });
}

fn reset_preserves_device_observations(engine: bool) {
    with_adapter(|ctx| {
        ctx.adapter.lifecycle = nv_win_core::gpu::AdapterLifecycle::Started;
        ctx.access.bind();
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        ctx.hw_exec = unsafe { HwExecManager::alloc_uninit() };
        assert!(!ctx.hw_exec.is_null());
        let mut sem = 48u64;
        let ch = unsafe { &mut (*ctx.hw_exec).channels[0] };
        ch.in_use = true;
        ch.ready = true;
        ch.node_ordinal = 2;
        ch.context_handle = 7;
        ch.sem_cpu_va
            .store(from_mut(&mut sem) as u64, Ordering::Release);
        ch.submitted_fence.store(51, Ordering::Release);
        ch.notified_fence.store(48, Ordering::Release);
        ctx.lanes[16].completed.store(48, Ordering::Release);
        ctx.lanes[16].submitted.store(48, Ordering::Release);
        // Unissued work also exists. No recovery backend in this fixture.
        for i in 1..=3 {
            accept_submission(&ctx.lanes[16], &mut ctx.tracking[16], i, 48 + i, 7, true);
        }
        let mut arg = [2u32, 0, 0xdeadbeef];
        if engine {
            unsafe {
                dxgk_ddi_reset_engine(from_mut(ctx).cast(), arg.as_mut_ptr().cast());
            }
        } else {
            unsafe {
                dxgk_ddi_reset_from_timeout(from_mut(ctx).cast());
            }
        }
        let observed = unsafe {
            (*ctx.hw_exec).channels[0]
                .notified_fence
                .load(Ordering::Acquire)
        };
        unsafe { ExFreePoolWithTag(ctx.hw_exec.cast(), NVWIN_POOL_TAG) };
        ctx.hw_exec = null_mut();
        assert_eq!(
            (
                sem,
                observed,
                ctx.lanes[16].completed.load(Ordering::Acquire)
            ),
            (48, 48, 48)
        );
        assert!(trace.packets.is_empty());
    });
}

#[test]
fn engine_reset_does_not_produce_gpu_completion() {
    reset_preserves_device_observations(true);
}

#[test]
fn adapter_reset_does_not_produce_gpu_completion() {
    reset_preserves_device_observations(false);
}

#[test]
fn synchronized_engine_reset_does_not_consume_work_on_sync_failure() {
    with_adapter(|ctx| {
        ctx.adapter.lifecycle = nv_win_core::gpu::AdapterLifecycle::Started;
        ctx.access.bind();
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        trace.fail_sync = true;
        ctx.lanes[0].preemption.request(14);
        let mut args = [0u32, 0, 0xabcd];
        let status =
            unsafe { dxgk_ddi_reset_engine(from_mut(ctx).cast(), args.as_mut_ptr().cast()) };
        assert_eq!(status, NtStatus::UNSUCCESSFUL.raw());
        assert_eq!(args[2], 0xabcd);
        assert_eq!(ctx.lanes[0].preemption.pending(), Some(14));
        assert!(trace.packets.is_empty());
    });
}

#[test]
fn idle_engine_reset_acknowledges_without_interrupt_even_without_a_channel() {
    with_adapter(|ctx| {
        ctx.adapter.lifecycle = nv_win_core::gpu::AdapterLifecycle::Started;
        ctx.access.bind();
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        ctx.lanes[0].preemption.request(17);
        ctx.lanes[8].preemption.request(11);
        let mut arg = [0u32, 0, 0xabcd];
        let status =
            unsafe { dxgk_ddi_reset_engine(from_mut(ctx).cast(), arg.as_mut_ptr().cast()) };
        assert_eq!((status, arg[2]), (0, 0));
        assert_eq!(ctx.lanes[0].preemption.pending(), None);
        assert_eq!(ctx.lanes[0].preemption.acknowledged(), 17);
        assert_eq!(ctx.lanes[8].preemption.pending(), Some(11));
        assert!(trace.packets.is_empty());
        assert_eq!(trace.dpcs, 0);
    });
}

#[test]
fn admitted_paging_has_a_private_snapshot_without_a_false_issue_timestamp() {
    with_adapter(|ctx| {
        ctx.adapter.lifecycle = nv_win_core::gpu::AdapterLifecycle::Started;
        ctx.access.bind();
        ctx.hw_exec = unsafe { HwExecManager::alloc_uninit() };
        let mut c = context(ctx);
        c.policy.class = 0;
        c.node_ordinal = 2;
        let mut private = [0u8; paging::PRIVATE_SIZE];
        crate::host::set_ticks(12345);
        assert_eq!(enqueue_paging_fill(ctx, &mut c, &mut private, 49), 0);
        let snapshot = *ctx.tracking[16].front().unwrap();
        unsafe { ExFreePoolWithTag(ctx.hw_exec.cast(), NVWIN_POOL_TAG) };
        ctx.hw_exec = null_mut();
        assert_eq!((snapshot.sequence, snapshot.fence), (1, 49));
        assert_eq!((snapshot.enqueue_ticks, snapshot.issue_ticks), (12345, 0));
        assert_eq!(
            (
                snapshot.private_kind,
                snapshot.context_mode,
                snapshot.channel_flags
            ),
            (0, 0, 4)
        );
        assert!(!snapshot.issued);
    });
}

#[test]
fn missing_hw_reset_provider_never_reports_success() {
    with_adapter(|ctx| {
        ctx.adapter.lifecycle = nv_win_core::gpu::AdapterLifecycle::Started;
        ctx.access.bind();
        let mut arg = [0u32, 0, 0x5555];
        assert_eq!(
            unsafe { dxgk_ddi_reset_hw_engine(from_mut(ctx).cast(), arg.as_mut_ptr().cast()) },
            NtStatus::UNSUCCESSFUL.raw()
        );
        assert_eq!(arg[2], 0x5555);
    });
}

#[test]
fn dependent_mask_contains_the_entire_affected_graphics_group() {
    with_adapter(|ctx| {
        for (node, expected) in [(0, 0x19), (1, 2), (2, 4), (3, 0x19), (4, 0x19)] {
            for engine in [0, 1, 0xffff_ffff] {
                let mut args = DxgkArgQueryDependentEngineGroup {
                    node_ordinal: node,
                    engine_ordinal: engine,
                    dependent_node_ordinal_mask: u64::MAX,
                };
                assert_eq!(
                    unsafe {
                        dxgk_ddi_query_dependent_engine_group(
                            from_mut(ctx).cast(),
                            from_mut(&mut args).cast(),
                        )
                    },
                    0
                );
                assert_eq!(
                    (
                        args.node_ordinal,
                        args.engine_ordinal,
                        args.dependent_node_ordinal_mask
                    ),
                    (node, engine, expected)
                );
            }
        }
    });
}

#[test]
fn engine_status_preserves_reserved_bits_and_uses_the_oldest_pending_issue() {
    with_adapter(|ctx| {
        let lane = gp_lane(2, 0).unwrap();
        let ticket = accept_submission(&ctx.lanes[lane], &mut ctx.tracking[lane], 1, 49, 7, true);
        let r = ctx.tracking[lane].record(ticket).unwrap();
        r.channel = 0x1234;
        r.issued = true;
        r.issue_ticks = 1000;
        let next = accept_submission(&ctx.lanes[lane], &mut ctx.tracking[lane], 2, 50, 7, true);
        let r = ctx.tracking[lane].record(next).unwrap();
        r.channel = 0x1234;
        r.issued = true;
        r.issue_ticks = 10_000_000;
        for (node, ticks, ok) in [
            (2, 20_000_999, 1),
            (2, 20_001_000, 0),
            (2, 30_000_000, 0),
            (1, 30_000_000, 1),
        ] {
            crate::host::set_ticks(ticks);
            let mut args = [node, 0, 0xa5a5_aaaau32 | (1 - ok)];
            assert_eq!(
                unsafe {
                    dxgk_ddi_query_engine_status(from_mut(ctx).cast(), args.as_mut_ptr().cast())
                },
                0
            );
            assert_eq!(args, [node, 0, 0xa5a5_aaaa | ok]);
        }
    });
}

fn reset_with_queued_work(whole_adapter: bool) {
    with_adapter(|ctx| {
        ctx.adapter.lifecycle = nv_win_core::gpu::AdapterLifecycle::Started;
        ctx.access.bind();
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        ctx.preemption_caps.bits |= 1 << 0x2d;
        ctx.hw_exec = unsafe { HwExecManager::alloc_uninit() };
        assert!(!ctx.hw_exec.is_null());
        let mut c = context(ctx);
        c.policy.class = 0;
        c.node_ordinal = 2;
        let mut private = [0u8; paging::PRIVATE_SIZE];
        let i = 16;
        let ticket = accept_submission(&ctx.lanes[i], &mut ctx.tracking[i], 1, 48, 7, true);
        assert!(ctx.tracking[i].begin_issue(ticket, 7, 4000));
        assert!(ctx.tracking[i].end_issue(ticket, true));
        assert_eq!(ctx.tracking[i].retire(|_| false), Some(48));
        ctx.gp_sequences[i] = 1;
        ctx.lanes[i].completed.store(48, Ordering::Release);
        crate::host::set_ticks(12345);
        assert_eq!(enqueue_paging_fill(ctx, &mut c, &mut private, 49), 0);
        ctx.lanes[i].preemption.request(6);
        let mut arg = [2u32, 0, 0xdeadbeef];
        let status = if whole_adapter {
            unsafe { dxgk_ddi_reset_from_timeout(from_mut(ctx).cast()) }
        } else {
            unsafe { dxgk_ddi_reset_engine(from_mut(ctx).cast(), arg.as_mut_ptr().cast()) }
        };
        let cursors = ctx.tracking[i].cursors();
        let record = ctx.tracking[i].front().copied();
        unsafe { ExFreePoolWithTag(ctx.hw_exec.cast(), NVWIN_POOL_TAG) };
        ctx.hw_exec = null_mut();
        assert_eq!(status, 0);
        assert_eq!(ctx.lanes[i].preemption.pending(), None);
        assert_eq!(ctx.lanes[i].preemption.acknowledged(), 6);
        assert_eq!(ctx.d3d_q_tail.load(Ordering::Acquire), 1);
        assert_eq!(
            ctx.d3d_q_head.load(Ordering::Acquire),
            u32::from(whole_adapter)
        );
        assert_eq!(
            ctx.lanes[i].queued.load(Ordering::Acquire),
            u32::from(!whole_adapter)
        );
        assert_eq!(
            (cursors.processed, cursors.submitted, cursors.cleaned),
            (1 + u32::from(whole_adapter), 2, 2)
        );
        assert_eq!((cursors.fence, cursors.issued_fence), (48, 48));
        if whole_adapter {
            assert!(record.is_none());
            assert!(!ctx.lanes[i].tracked.load(Ordering::Acquire));
        } else {
            assert_eq!(arg[2], 48);
            let r = record.unwrap();
            assert_eq!((r.sequence, r.fence, r.flags, r.issued), (2, 49, 0, false));
            assert!(ctx.tracking[i].begin_issue(1, 9, 13000));
        }
        assert_eq!(ctx.lanes[i].completed.load(Ordering::Acquire), 48);
        assert!(trace.packets.is_empty());
    });
}

#[test]
fn engine_equal_fences_do_not_cancel_the_deferred_record() {
    reset_with_queued_work(false)
}

#[test]
fn adapter_clean_up_discards_deferred_work_and_acknowledges_preemption() {
    reset_with_queued_work(true)
}

#[test]
fn active_dma_requires_recovery_before_cleanup() {
    with_adapter(|ctx| {
        ctx.adapter.lifecycle = nv_win_core::gpu::AdapterLifecycle::Started;
        ctx.access.bind();
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        let ticket = accept_submission(&ctx.lanes[0], &mut ctx.tracking[0], 1, 3, 7, true);
        assert!(ctx.tracking[0].begin_issue(ticket, 7, 10));
        assert!(ctx.tracking[0].end_issue(ticket, false));
        let mut arg = [0u32, 0, 0xabc];
        let engine =
            unsafe { dxgk_ddi_reset_engine(from_mut(ctx).cast(), arg.as_mut_ptr().cast()) };
        let whole = unsafe { dxgk_ddi_reset_from_timeout(from_mut(ctx).cast()) };
        assert_ne!(engine, 0);
        assert_ne!(whole, 0);
        assert!(ctx.tracking[0].unresolved_dma());
        assert_eq!(ctx.lanes[0].completed.load(Ordering::Acquire), 0);
        assert!(trace.packets.is_empty());
    })
}

#[test]
fn adapter_requires_a_matching_release_from_each_sibling() {
    with_adapter(|ctx| {
        ctx.adapter.lifecycle = nv_win_core::gpu::AdapterLifecycle::Started;
        ctx.access.bind();
        ctx.hw_exec = unsafe { HwExecManager::alloc_uninit() };
        assert!(!ctx.hw_exec.is_null());
        let mut value = 8u64;
        let ch = unsafe { &mut (*ctx.hw_exec).channels[0] };
        ch.in_use = true;
        ch.ready = true;
        ch.submitted_fence.store(10, Ordering::Release);
        ch.notified_fence.store(10, Ordering::Release);
        let sibling = &mut ch.siblings[1];
        sibling.ready = true;
        sibling
            .sem_cpu_va
            .store(from_mut(&mut value) as u64, Ordering::Release);
        sibling.submitted_fence.store(9, Ordering::Release);
        ctx.lanes[8].preemption.request(12);
        let arg = from_mut(ctx).cast();
        assert_eq!(
            unsafe { dxgk_ddi_reset_from_timeout(arg) },
            NtStatus::UNSUCCESSFUL.raw()
        );
        assert_eq!(value, 8);
        assert_eq!(ctx.lanes[8].preemption.pending(), Some(12));
        unsafe { core::ptr::write_volatile(&mut value, 9) };
        let result = unsafe { dxgk_ddi_reset_from_timeout(arg) };
        unsafe { ExFreePoolWithTag(ctx.hw_exec.cast(), NVWIN_POOL_TAG) };
        ctx.hw_exec = null_mut();
        assert_eq!((result, value), (0, 9));
        assert_eq!(ctx.lanes[8].preemption.acknowledged(), 12);
    })
}

#[test]
fn failed_hardware_recovery_pins_the_aborted_record() {
    with_adapter(|ctx| {
        ctx.adapter.lifecycle = nv_win_core::gpu::AdapterLifecycle::Started;
        ctx.access.bind();
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        let ticket = accept_submission(&ctx.lanes[0], &mut ctx.tracking[0], 1, 8, 11, true);
        {
            let r = ctx.tracking[0].record(ticket).unwrap();
            r.channel_flags = 4;
            r.context_mode = 1;
        }
        assert!(ctx.tracking[0].begin_issue(ticket, 12, 120));
        assert!(ctx.tracking[0].end_issue(ticket, false));
        let mut args = [0u32, 0, 0xffff];
        let status =
            unsafe { dxgk_ddi_reset_engine(from_mut(ctx).cast(), args.as_mut_ptr().cast()) };
        assert_eq!((status, args[2]), (NtStatus::UNSUCCESSFUL.raw(), 8));
        assert_eq!(ctx.tracking[0].retire(|_| true), None);
        assert!(ctx.tracking[0].unresolved_dma());
        assert_eq!(ctx.tracking[0].outstanding(), 1);
        assert!(trace.packets.is_empty());
    });
}

#[test]
fn publication_null_device_is_distinct_from_null_process() {
    let mut device: DxgkArgCreateDevice = unsafe { core::mem::zeroed() };
    let mut process: DxgkArgCreateProcess = unsafe { core::mem::zeroed() };
    device.h_device = 0x1234usize as Pvoid;
    process.h_kmd_process = 0x4567usize as Pvoid;
    assert_eq!(
        unsafe { dxgk_ddi_create_process(null_mut(), &mut process) },
        NtStatus::INVALID_PARAMETER.raw()
    );
    assert_eq!(process.h_kmd_process as usize, 0x4567);
    assert_eq!(
        unsafe { dxgk_ddi_create_device(null_mut(), &mut device) },
        NtStatus::NO_MEMORY.raw()
    );
    assert_eq!(device.h_device as usize, 0x1234);
}

#[test]
fn publication_unavailable_device_preserves_input_owner() {
    with_adapter(|ctx| {
        let mut device: DxgkArgCreateDevice = unsafe { core::mem::zeroed() };
        let mut owner = WddmProcessWrapper {
            adapter: ctx,
            handle: 0x874,
        };
        device.h_device = 0x1234usize as Pvoid;
        device.h_kmd_process = from_mut(&mut owner).cast();
        let original = device.h_kmd_process;
        let result = unsafe { dxgk_ddi_create_device(from_mut(ctx).cast(), &mut device) };
        assert_eq!(
            (result, device.h_device, device.h_kmd_process),
            (NtStatus::NO_MEMORY.raw(), null_mut(), original)
        );
    });
}

#[test]
fn publication_unavailable_process_clears_only_the_output() {
    with_adapter(|ctx| {
        let mut process: DxgkArgCreateProcess = unsafe { core::mem::zeroed() };
        process.h_dxgk_process = 0x1234usize as Pvoid;
        process.h_kmd_process = 0x4567usize as Pvoid;
        process.flags = 4;
        let adapter = from_mut(ctx).cast();
        let result = unsafe { dxgk_ddi_create_process(adapter, &mut process) };
        let actual = (
            result,
            process.h_dxgk_process as usize,
            process.h_kmd_process.is_null(),
            process.flags,
        );
        if result == 0 {
            unsafe { dxgk_ddi_destroy_process(adapter, process.h_kmd_process) };
        }
        assert_eq!(actual, (NtStatus::NO_MEMORY.raw(), 0x1234, true, 4));
    });
}

#[test]
fn publication_null_device_release() {
    assert_eq!(
        unsafe { dxgk_ddi_destroy_device(null_mut()) },
        NtStatus::SUCCESS.raw()
    );
}

#[test]
fn publication_allocation_rejects_before_batch_validation() {
    with_adapter(|ctx| {
        let mut a: DxgkArgCreateAllocation = unsafe { core::mem::zeroed() };
        a.h_resource = 0x6789usize as Pvoid;
        let status =
            unsafe { dxgk_ddi_create_allocation(from_mut(ctx).cast(), from_mut(&mut a).cast()) };
        assert_eq!(
            (status, a.h_resource),
            (NtStatus::NO_MEMORY.raw(), null_mut())
        );
    });
}

#[test]
fn publication_allocation_distinguishes_pool_and_adapter_failures() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let mut private = private_allocation([1; 3]);
        let mut info = from_private(&mut private);
        let mut a: DxgkArgCreateAllocation = unsafe { core::mem::zeroed() };
        a.h_resource = 0x6789usize as Pvoid;
        a.num_allocations = 1;
        a.p_allocation_info = &mut info;
        crate::host::fail_next_allocation();
        let status =
            unsafe { dxgk_ddi_create_allocation(from_mut(ctx).cast(), from_mut(&mut a).cast()) };
        assert_eq!(
            (status, a.h_resource as usize),
            (NtStatus::NO_MEMORY.raw(), 0x6789)
        );
        ctx.access.unbind();
        let status =
            unsafe { dxgk_ddi_create_allocation(from_mut(ctx).cast(), from_mut(&mut a).cast()) };
        assert_eq!(
            (status, a.h_resource as usize),
            (NtStatus::NO_MEMORY.raw(), 0)
        );
    });
}

#[test]
fn publication_allocation_storage_survives_more_than_8192_live_allocations() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let start = crate::host::pool_balance();
        let mut live = std::vec::Vec::new();
        for _ in 0..8193 {
            let mut private = private_allocation([1; 3]);
            let mut info = from_private(&mut private);
            unsafe { create_allocation_record(ctx, &mut info) }.unwrap();
            live.push(info.h_allocation);
        }
        assert_eq!(ctx.allocations.count, 8193);
        for flags in [0, 1] {
            for resource in [0, 0x6789usize] {
                let mut private = private_allocation([1; 3]);
                let mut info = from_private(&mut private);
                let mut a: DxgkArgCreateAllocation = unsafe { core::mem::zeroed() };
                a.h_resource = resource as Pvoid;
                a.num_allocations = 1;
                a.p_allocation_info = &mut info;
                a.flags = flags;
                let adapter = from_mut(ctx).cast();
                assert_eq!(
                    unsafe { dxgk_ddi_create_allocation(adapter, from_mut(&mut a).cast()) },
                    0
                );
                assert!(!info.h_allocation.is_null());
                let mut destroy: DxgkArgDestroyAllocation = unsafe { core::mem::zeroed() };
                destroy.num_allocations = 1;
                destroy.p_allocation_list = &info.h_allocation;
                destroy.h_resource = a.h_resource;
                assert_eq!(
                    unsafe { dxgk_ddi_destroy_allocation(adapter, from_mut(&mut destroy).cast()) },
                    0
                );
                assert_eq!(a.h_resource as usize, resource);
            }
        }
        for a in live.into_iter().rev() {
            unsafe { release_allocation_record(ctx, a) };
        }
        assert_eq!(ctx.allocations.count, 0);
        assert_eq!(crate::host::pool_balance(), start);
    });
}

#[test]
fn publication_null_allocation_teardown() {
    assert_eq!(
        unsafe { dxgk_ddi_destroy_allocation(null_mut(), null_mut()) },
        0
    );
}

#[derive(Default)]
struct RangeProbe {
    requests: std::vec::Vec<Reservation>,
    statuses: std::vec::Vec<i32>,
    nested_release: Option<(*mut WddmAdapterContext, Pvoid)>,
    released: Option<i32>,
}

unsafe extern "system" fn reserve_probe(device: Handle, request: *mut Reservation) -> i32 {
    let probe = unsafe { &mut *device.cast::<RangeProbe>() };
    let r = unsafe { &mut *request };
    let status = probe
        .statuses
        .get(probe.requests.len())
        .copied()
        .unwrap_or(0);
    probe.requests.push(*r);
    if let Some((adapter, h)) = probe.nested_release.take() {
        probe.released = Some(unsafe { dxgk_ddi_destroy_process(adapter.cast(), h) });
    }
    r.start = r.base + 0x2000_0000;
    r.flags |= 0x400;
    status
}

fn publication_fixture(ctx: &mut WddmAdapterContext, probe: &mut RangeProbe) -> Pvoid {
    ctx.access.bind();
    ctx.dxgk_interface.device_handle = from_mut(probe).cast();
    ctx.reserve_range = Some(reserve_probe);
    ctx.reservation_extra = 0x2000_0000;
    from_mut(ctx).cast()
}

fn create_owner(adapter: Pvoid, os: usize, flags: u32) -> Result<Pvoid, i32> {
    let mut arg: DxgkArgCreateProcess = unsafe { core::mem::zeroed() };
    arg.h_kmd_process = 0x321usize as Pvoid;
    arg.h_dxgk_process = os as Pvoid;
    arg.flags = flags;
    let result = unsafe { dxgk_ddi_create_process(adapter, &mut arg) };
    assert_eq!(arg.h_dxgk_process as usize, os);
    assert_eq!(arg.flags, flags);
    if result == 0 {
        assert!(!arg.h_kmd_process.is_null());
        Ok(arg.h_kmd_process)
    } else {
        assert!(arg.h_kmd_process.is_null());
        Err(result)
    }
}

fn create_owner_device(adapter: Pvoid, owner: Pvoid, flags: u32) -> Result<Pvoid, i32> {
    let mut arg: DxgkArgCreateDevice = unsafe { core::mem::zeroed() };
    arg.h_device = 0xb54usize as Pvoid;
    arg.h_kmd_process = owner;
    arg.flags = flags;
    let result = unsafe { dxgk_ddi_create_device(adapter, &mut arg) };
    if result == 0 {
        assert_eq!(arg.h_kmd_process, owner);
        assert!(!arg.h_device.is_null());
        Ok(arg.h_device)
    } else {
        assert!(arg.h_device.is_null() && arg.h_kmd_process.is_null());
        Err(result)
    }
}

#[test]
fn publication_interface_tail_needs_both_version_and_extent() {
    let mut v: DxgkInterfaceV2 = unsafe { core::mem::zeroed() };
    v.reserve = Some(reserve_probe);
    for (version, size, available) in [
        (0x5022, 0x120, false),
        (0x5023, 0x11f, false),
        (0x5023, 0x120, true),
        (0xb004, 0x170, true),
    ] {
        v.prefix.version = version;
        v.prefix.size = size;
        let result = unsafe { DxgkInterface::reserve_callback(from_mut(&mut v).cast()) };
        assert_eq!(result.is_some(), available);
    }
    let short = DxgkInterface::empty();
    assert!(unsafe { DxgkInterface::reserve_callback(&short) }.is_none());
}

#[test]
fn publication_reservations_and_failures_preserve_the_ddi_contract() {
    with_adapter(|ctx| {
        let mut probe = RangeProbe::default();
        let a = publication_fixture(ctx, &mut probe);
        assert_eq!(
            create_owner(a, 42, 4),
            Err(NtStatus::INVALID_PARAMETER.raw())
        );
        crate::host::fail_next_allocation();
        assert_eq!(create_owner(a, 42, 0), Err(NtStatus::NO_MEMORY.raw()));
        assert!(probe.requests.is_empty());
        probe.statuses = std::vec![1, 0];
        let p = create_owner(a, 42, 0).unwrap();
        assert_eq!(probe.requests.len(), 2);
        let r = &probe.requests;
        assert_eq!(
            (r[0].process, r[0].size, r[0].base, r[0].flags),
            (42, 0xe0000000, 0x20000000, 1)
        );
        assert_eq!(
            (r[1].process, r[1].size, r[1].base, r[1].flags),
            (42, 0x120000000, 0x100000000, 0x400)
        );
        assert!(r.iter().all(|x| x.alignment == 0x20000000 && x.start == 0));
        let handle = ctx.wddm_state.process_owner(p as usize).unwrap();
        let ranges = ctx.wddm_state.process_ranges(handle).unwrap();
        assert_eq!(
            (ranges.user.start, ranges.private.start),
            (0x4000_0000, 0x1_2000_0000)
        );
        crate::host::fail_next_allocation();
        assert_eq!(create_owner_device(a, p, 1), Err(NtStatus::NO_MEMORY.raw()));
        assert_eq!(ctx.wddm_state.system_device(), None);
        assert_eq!(unsafe { dxgk_ddi_destroy_process(a, p) }, 0);
        assert_eq!(ctx.wddm_state.process_owner(p as usize), None);
        for statuses in [std::vec![-1], std::vec![0, -1], std::vec![0, 1]] {
            probe.requests.clear();
            probe.statuses = statuses;
            for _ in 0..70 {
                probe.requests.clear();
                assert_eq!(create_owner(a, 42, 0), Err(NtStatus::NO_MEMORY.raw()));
                assert_eq!(probe.requests.len(), probe.statuses.len());
            }
        }
        ctx.reserve_range = None;
        assert_eq!(create_owner(a, 7, 0), Err(NtStatus::NO_MEMORY.raw()));
        let worker = create_owner(a, 7, 8).unwrap();
        assert_eq!(unsafe { dxgk_ddi_destroy_process(a, worker) }, 0);
        assert_eq!(
            unsafe { dxgk_ddi_destroy_process(a, 0x1234_deadcafeusize as Pvoid) },
            NtStatus::INVALID_PARAMETER.raw()
        );
    });
}

#[test]
fn publication_system_reuse_and_last_device_invalidation_are_independent() {
    with_adapter(|ctx| {
        let mut probe = RangeProbe::default();
        let a = publication_fixture(ctx, &mut probe);
        let p = create_owner(a, 10, 1).unwrap();
        let second = create_owner(a, 20, 1).unwrap();
        assert_eq!(p, second);
        assert_eq!(unsafe { dxgk_ddi_destroy_process(a, second) }, 0);
        let third = create_owner(a, 30, 1).unwrap();
        assert_eq!(third, p);
        assert_eq!(
            probe
                .requests
                .iter()
                .map(|r| r.process)
                .collect::<std::vec::Vec<_>>(),
            [10, 10, 20]
        );
        assert!(probe
            .requests
            .iter()
            .all(|r| (r.base, r.size, r.flags) == (0x20000000, 0x40000000, 0)));
        let d1 = create_owner_device(a, p, 1).unwrap();
        let d2 = create_owner_device(a, p, 0).unwrap();
        let id = unsafe { (*d1.cast::<WddmDeviceWrapper>()).handle };
        assert_eq!(ctx.wddm_state.system_device(), Some(id));
        assert_eq!(
            ctx.wddm_state.device_owner(id),
            ctx.wddm_state.process_owner(p as usize)
        );
        assert_eq!(unsafe { dxgk_ddi_destroy_device(d1) }, 0);
        assert_eq!(ctx.wddm_state.system_device(), None);
        let fourth = create_owner(a, 40, 1).unwrap();
        assert_eq!(fourth, p);
        assert_eq!(unsafe { dxgk_ddi_destroy_device(d2) }, 0);
        let other = create_owner(a, 50, 1).unwrap();
        assert_ne!(other, p);
        for token in [p, third, fourth] {
            assert_eq!(unsafe { dxgk_ddi_destroy_process(a, token) }, 0);
        }
        assert!(ctx.wddm_state.process_owner(p as usize).is_none());
        let also_other = create_owner(a, 60, 1).unwrap();
        assert_eq!(also_other, other);
        ctx.access.unbind();
        for token in [other, also_other] {
            assert_eq!(unsafe { dxgk_ddi_destroy_process(a, token) }, 0);
        }
    });
}

#[test]
fn publication_process_release_detaches_existing_devices_and_rejects_stale_tokens() {
    with_adapter(|ctx| {
        let mut probe = RangeProbe::default();
        let a = publication_fixture(ctx, &mut probe);
        let p = create_owner(a, 10, 1).unwrap();
        let d = create_owner_device(a, p, 1).unwrap();
        let id = unsafe { (*d.cast::<WddmDeviceWrapper>()).handle };
        assert_eq!(unsafe { dxgk_ddi_destroy_process(a, p) }, 0);
        assert_eq!(ctx.wddm_state.device_owner(id), None);
        assert_eq!(create_owner_device(a, p, 0), Err(NtStatus::NO_MEMORY.raw()));
        assert_eq!(unsafe { dxgk_ddi_destroy_device(d) }, 0);
        assert_eq!(
            unsafe { dxgk_ddi_destroy_process(a, p) },
            NtStatus::INVALID_PARAMETER.raw()
        );
    });
}

#[test]
fn publication_pending_reservation_keeps_cached_storage_alive_across_reentry() {
    with_adapter(|ctx| {
        let mut probe = RangeProbe::default();
        let a = publication_fixture(ctx, &mut probe);
        for outcome in [0, -1] {
            probe.requests.clear();
            probe.statuses = std::vec![0, outcome];
            let p = create_owner(a, 75, 1).unwrap();
            probe.nested_release = Some((a.cast(), p));
            let next = create_owner(a, 76, 1);
            assert_eq!(probe.released.take(), Some(0));
            if outcome == 0 {
                assert_eq!(next, Ok(p));
                assert_eq!(unsafe { dxgk_ddi_destroy_process(a, p) }, 0);
            } else {
                assert_eq!(next, Err(NtStatus::NO_MEMORY.raw()));
            }
            assert!(ctx.wddm_state.process_owner(p as usize).is_none());
        }
    });
}

#[test]
fn publication_recovery_latch_is_consumed_only_by_eligible_operations() {
    with_adapter(|ctx| {
        let a = from_mut(ctx).cast();
        let mut q: DxgkArgCreateDevice = unsafe { core::mem::zeroed() };
        for phase in 0..=4 {
            for reason in 0..=6 {
                ctx.access = Access::new(true, phase, reason, u32::MAX);
                assert_eq!(check_engine_reset(ctx, 0, 1), Err(NtStatus::NOT_SUPPORTED));
                assert_eq!(ctx.access.latch(), u32::MAX);
                let blocked = phase != 0 && matches!(reason, 2 | 3);
                assert_eq!(
                    check_engine_reset(ctx, 99, 0),
                    Err(if blocked {
                        NtStatus::NOT_SUPPORTED
                    } else {
                        NtStatus::INVALID_PARAMETER
                    })
                );
                assert_eq!(ctx.access.latch(), if blocked { u32::MAX } else { 0 });
            }
            ctx.access = Access::new(true, phase, 0, 1);
            assert_eq!(check_engine_reset(ctx, 0, 0), Err(NtStatus::NOT_SUPPORTED));
            let d = create_owner_device(a, null_mut(), 0).unwrap();
            assert_eq!(ctx.access.latch(), 1);
            assert_eq!(unsafe { dxgk_ddi_destroy_device(d) }, 0);
            ctx.access = Access::new(false, phase, 0, u32::MAX);
            assert_eq!(
                unsafe { dxgk_ddi_create_device(a, &mut q) },
                NtStatus::NO_MEMORY.raw()
            );
            assert_eq!(ctx.access.latch(), if phase == 0 { u32::MAX } else { 0 });
        }
    });
}

#[test]
fn publication_open_rejection_clears_only_the_first_output_before_validation() {
    with_adapter(|ctx| {
        let mut device = WddmDeviceWrapper {
            opens: allocation::Device::new(0),
            adapter: ctx,
            handle: ctx.wddm_state.create_device(0).unwrap(),
        };
        let mut args: DxgkArgOpenAllocation = unsafe { core::mem::zeroed() };
        let mut items: [DxgkOpenAllocationInfo; 2] = unsafe { core::mem::zeroed() };
        args.num_allocations = 2;
        args.p_open_allocation = items.as_mut_ptr();
        for access in [Access::default(), Access::new(true, 2, 0, 1)] {
            ctx.access = access;
            items[0].h_device_specific_allocation = 0xabcusize as Pvoid;
            items[1].h_device_specific_allocation = 0xdefusize as Pvoid;
            let status = unsafe {
                dxgk_ddi_open_allocation(from_mut(&mut device).cast(), from_mut(&mut args).cast())
            };
            assert_eq!(status, NtStatus::NO_MEMORY.raw());
            assert!(items[0].h_device_specific_allocation.is_null());
            assert_eq!(items[1].h_device_specific_allocation as usize, 0xdef);
        }
    });
}

#[test]
fn allocation_os_id_without_acquisition_is_never_a_device_handle() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let mut device = WddmDeviceWrapper {
            opens: allocation::Device::new(0),
            adapter: ctx,
            handle: ctx.wddm_state.create_device(0).unwrap(),
        };
        let mut p = private_allocation([1; 3]);
        let mut item = DxgkOpenAllocationInfo {
            h_allocation: 0x1234,
            p_private_driver_data: p.as_mut_ptr().cast(),
            private_driver_data_size: 0x24a,
            h_device_specific_allocation: 0x4567usize as Pvoid,
            _pad0: 0,
            _pad1: 0,
        };
        let mut args: DxgkArgOpenAllocation = unsafe { core::mem::zeroed() };
        args.p_open_allocation = &mut item;
        args.num_allocations = 1;
        let st = unsafe {
            dxgk_ddi_open_allocation(from_mut(&mut device).cast(), from_mut(&mut args).cast())
        };
        assert_eq!(
            (st, item.h_device_specific_allocation as usize),
            (NtStatus::INVALID_PARAMETER.raw(), 0x4567)
        );
    });
}

#[test]
fn allocation_open_array_allocation_precedes_item_validation() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let mut device = WddmDeviceWrapper {
            opens: allocation::Device::new(0),
            adapter: ctx,
            handle: ctx.wddm_state.create_device(0).unwrap(),
        };
        let mut item: DxgkOpenAllocationInfo = unsafe { core::mem::zeroed() };
        let mut args: DxgkArgOpenAllocation = unsafe { core::mem::zeroed() };
        args.p_open_allocation = &mut item;
        args.num_allocations = 1;
        crate::host::fail_next_allocation();
        let st = unsafe {
            dxgk_ddi_open_allocation(from_mut(&mut device).cast(), from_mut(&mut args).cast())
        };
        assert_eq!(st, NtStatus::NO_MEMORY.raw());
    });
}

#[test]
fn allocation_describe_null_outer_arguments_follow_the_wrapper_contract() {
    assert_eq!(
        unsafe { dxgk_ddi_describe_allocation(null_mut(), null_mut()) },
        0
    );
}

#[test]
fn allocation_open_inactive_zero_count_never_writes_past_the_list() {
    with_adapter(|ctx| {
        let mut device = WddmDeviceWrapper {
            opens: allocation::Device::new(0),
            adapter: ctx,
            handle: ctx.wddm_state.create_device(0).unwrap(),
        };
        let mut item: DxgkOpenAllocationInfo = unsafe { core::mem::zeroed() };
        item.h_device_specific_allocation = 0x123usize as Pvoid;
        let mut args: DxgkArgOpenAllocation = unsafe { core::mem::zeroed() };
        args.p_open_allocation = &mut item;
        let st = unsafe {
            dxgk_ddi_open_allocation(from_mut(&mut device).cast(), from_mut(&mut args).cast())
        };
        assert_eq!(st, NtStatus::NO_MEMORY.raw());
        // A non-null pointer with no WDK elements grants no writable storage.
        assert_eq!(item.h_device_specific_allocation as usize, 0x123);
    });
}

// Synthetic dxgkrnl service. Use different address spaces for the OS
// object ID, driver backing pointer, release cookie and per-device handle.
#[derive(Default)]
struct HandleTrace {
    value: Pvoid,
    reject: u32,
    retire_at: u32,
    adapter: *mut WddmAdapterContext,
    events: std::vec::Vec<(u32, usize, isize)>,
    malformed: bool,
}

std::thread_local! {
    static HANDLES:core::cell::RefCell<HandleTrace>=core::cell::RefCell::new(HandleTrace::default());
}
const COOKIE: usize = 0x101_00000000;
unsafe extern "system" fn acquire_probe(req: *const allocation::Request, out: *mut Pvoid) -> Pvoid {
    let req = unsafe { &*req };
    let id = req.id;
    crate::host::trace_event(5, id as usize);
    // Even a failed resolution may have touched the cookie output.
    unsafe {
        *out = (COOKIE | id as usize) as Pvoid;
    }
    let (ptr, retire) = HANDLES.with_borrow_mut(|t| {
        t.malformed |= req.kind != 1 || req.flags != 0 || SpinLock::current_irql() != 0;
        t.events.push((0, id as usize, crate::host::pool_balance()));
        (
            if id == t.reject { null_mut() } else { t.value },
            if id == t.retire_at {
                t.adapter
            } else {
                null_mut()
            },
        )
    });
    if !retire.is_null() {
        unsafe { release_allocation_record(retire, ptr) }
    }
    ptr
}
unsafe extern "system" fn release_probe(rel: allocation::Release) {
    crate::host::trace_event(6, rel.cookie as usize);
    HANDLES.with_borrow_mut(|t| {
        t.malformed |= rel.kind != 1 || SpinLock::current_irql() != 0;
        t.events
            .push((1, rel.cookie as usize, crate::host::pool_balance()));
    });
}
fn handle_probes() -> allocation::Callbacks {
    allocation::Callbacks {
        acquire: Some(acquire_probe),
        release: Some(release_probe),
    }
}
fn resolve_to(ctx: &mut WddmAdapterContext, value: Pvoid, reject: u32) {
    ctx.handles = handle_probes();
    HANDLES.with_borrow_mut(|t| {
        *t = HandleTrace {
            value,
            reject,
            adapter: ctx,
            ..Default::default()
        }
    });
}
fn expect_events(acq: usize, release: usize, base: isize, surviving: usize) {
    HANDLES.with_borrow(|t| {
        assert!(!t.malformed);
        assert_eq!(t.events.len(), acq + release);
        for i in 0..acq {
            // Array, current tracking node, and two records for
            // each previously successful opening.
            assert_eq!(t.events[i], (0, i + 1, base + 2 + 2 * i as isize));
        }
        for i in 0..release {
            // Scratch and any failed batch's published H are gone.
            // The tracking node itself is freed after each callback.
            assert_eq!(
                t.events[acq + i],
                (
                    1,
                    COOKIE | (i + 1),
                    base + (surviving + release - i) as isize
                )
            );
        }
    });
}
fn registered_surface(ctx: &mut WddmAdapterContext, p: &mut [u8; 0x24a]) -> Pvoid {
    let mut info = from_private(p);
    unsafe { create_allocation_record(ctx, &mut info) }.unwrap();
    info.h_allocation
}
fn open_items<const N: usize>(p: &mut [[u8; 0x24a]; N]) -> [DxgkOpenAllocationInfo; N] {
    core::array::from_fn(|i| DxgkOpenAllocationInfo {
        h_allocation: i as u32 + 1,
        _pad0: 0,
        p_private_driver_data: p[i].as_mut_ptr().cast(),
        private_driver_data_size: 0x24a,
        _pad1: 0,
        h_device_specific_allocation: (i + 1) as Pvoid,
    })
}
fn try_open(device: Pvoid, items: &mut [DxgkOpenAllocationInfo], mode: u32, flags: u32) -> i32 {
    let mut args: DxgkArgOpenAllocation = unsafe { core::mem::zeroed() };
    args.num_allocations = items.len() as u32;
    args.p_open_allocation = items.as_mut_ptr();
    args.flags = flags;
    args.subresource_index = mode;
    unsafe { dxgk_ddi_open_allocation(device, from_mut(&mut args).cast()) }
}
fn try_close(device: Pvoid, items: &[Pvoid]) {
    let mut args = allocation::Close {
        count: items.len() as u32,
        pad: 0,
        list: items.as_ptr(),
    };
    assert_eq!(
        unsafe { dxgk_ddi_close_allocation(device, from_mut(&mut args).cast()) },
        0
    );
}

#[test]
fn acquisition_requires_complete_versioned_callback_pair() {
    let mut ext: allocation::Interface = unsafe { core::mem::zeroed() };
    ext.handles = handle_probes();
    for (ver, size, expect) in [
        (0x500f, 0x130, false),
        (0x5010, 0x128, false),
        (0x5010, 0x12f, false),
        (0x5010, 0x130, true),
        (0xb004, 0x800, true),
    ] {
        ext.prefix.prefix.version = ver;
        ext.prefix.prefix.size = size;
        let cb = unsafe { allocation::Callbacks::load(&ext.prefix.prefix) };
        assert_eq!(
            (cb.acquire.is_some(), cb.release.is_some()),
            (expect, expect)
        );
    }
    with_adapter(|ctx| {
        ctx.access.bind();
        let d = create_owner_device(from_mut(ctx).cast(), null_mut(), 0).unwrap();
        resolve_to(ctx, 0x123usize as Pvoid, 0);
        ctx.handles.release = None;
        let mut p = [[0; 0x24a]];
        let mut items = open_items(&mut p);
        assert_eq!(
            try_open(d, &mut items, 0, 0),
            NtStatus::INVALID_PARAMETER.raw()
        );
        expect_events(0, 0, 1, 0);
        assert_eq!(unsafe { dxgk_ddi_destroy_device(d) }, 0);
        assert_eq!(crate::host::pool_balance(), 0);
    })
}

#[test]
fn allocation_same_id_multiple_openings_outlive_registration_and_close_once() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let adapter = from_mut(ctx).cast();
        let d = create_owner_device(adapter, null_mut(), 0).unwrap();
        let d2 = create_owner_device(adapter, null_mut(), 2).unwrap();
        let a = registered_surface(ctx, &mut private_allocation([1; 3]));
        let b = a.cast::<allocation::Backing>();
        resolve_to(ctx, a, 0);
        let mut p = [[0; 0x24a]; 3];
        let mut items = open_items(&mut p);
        assert_eq!(try_open(d, &mut items[..2], 0, 0), 0);
        expect_events(2, 2, 3, 2);
        items[2].h_allocation = 1;
        resolve_to(ctx, a, 0);
        assert_eq!(try_open(d2, &mut items[2..], 0, 0), 0);
        expect_events(1, 1, 5, 1);
        let h = items.each_ref().map(|i| i.h_device_specific_allocation);
        assert!(h[2] != h[0] && h[0] != h[1]);
        for (i, v) in h.iter().enumerate() {
            let opening = unsafe { &*v.cast::<allocation::Opening>() };
            assert_eq!(
                (opening.backing, opening.id, opening.flags),
                (b, [1, 2, 1][i], 0x3ffc)
            );
        }
        assert_eq!(unsafe { ((*b).refs.count(), (*b).count) }, (5, 3));
        try_close(d2, &[h[0], null_mut()]);
        assert_eq!(unsafe { (*b).refs.count() }, 5);
        try_close(d, &[h[1], h[1]]);
        assert_eq!(unsafe { (*b).refs.count() }, 4);
        unsafe {
            release_allocation_record(ctx, a);
            release_allocation_record(ctx, a);
        }
        assert_eq!(ctx.allocations.count, 0);
        assert_eq!(unsafe { ((*b).refs.count(), (*b).count) }, (2, 2));
        assert_eq!(
            unsafe { (*h[0].cast::<allocation::Opening>()).flags },
            0xbffc
        );
        // A retired pointer is no longer eligible for a new Open.
        resolve_to(ctx, a, 0);
        assert_eq!(
            try_open(d, &mut items[..1], 0, 0),
            NtStatus::INVALID_PARAMETER.raw()
        );
        expect_events(1, 1, 5, 0);
        ctx.access.unbind();
        let list = [null_mut(), h[0]];
        try_close(d, &list);
        assert_eq!(list, [null_mut(), h[0]]);
        assert_eq!(unsafe { (*b).refs.count() }, 1);
        assert_eq!(unsafe { dxgk_ddi_destroy_device(d2) }, 0);
        assert_eq!(crate::host::pool_balance(), 1);
        assert_eq!(unsafe { dxgk_ddi_destroy_device(d) }, 0);
        assert_eq!(crate::host::pool_balance(), 0);
    });
}

#[test]
fn allocation_open_failure_order_and_rollback_are_per_entry() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let d = create_owner_device(from_mut(ctx).cast(), null_mut(), 0).unwrap();
        let a = registered_surface(ctx, &mut private_allocation([1; 3]));
        let b = a.cast::<allocation::Backing>();
        let base = crate::host::pool_balance();
        let invalid = NtStatus::INVALID_PARAMETER.raw();
        let oom = NtStatus::NO_MEMORY.raw();
        // (failed allocation attempt, bad OS ID, bad private record, status,
        //  acquire calls, release calls, published then withdrawn)
        for (fail, id, short, status, acquires, releases, cleared) in [
            (1, 0, 0, oom, 0, 0, 0),
            (2, 0, 0, invalid, 0, 0, 0),
            (3, 0, 0, oom, 1, 1, 0),
            (4, 0, 0, invalid, 1, 1, 1),
            (5, 0, 0, oom, 2, 2, 1),
            (6, 0, 0, invalid, 2, 2, 2),
            (7, 0, 0, oom, 3, 3, 2),
            (0, 1, 0, invalid, 1, 0, 0),
            (0, 2, 0, invalid, 2, 1, 1),
            (0, 3, 0, invalid, 3, 2, 2),
            (0, 0, 3, invalid, 3, 3, 2),
            (0, 0, 2, invalid, 2, 2, 1),
        ] {
            let mut p = [[0; 0x24a]; 3];
            let mut items = open_items(&mut p);
            if short != 0 {
                items[short - 1].private_driver_data_size -= 1;
            }
            resolve_to(ctx, a, id);
            crate::host::fail_allocation(fail);
            assert_eq!(try_open(d, &mut items, 0, 0), status);
            expect_events(acquires, releases, base, 0);
            for (i, item) in items.iter().enumerate() {
                assert_eq!(
                    item.h_device_specific_allocation as usize,
                    if i < cleared { 0 } else { i + 1 }
                );
            }
            assert_eq!(unsafe { ((*b).refs.count(), (*b).count) }, (2, 0));
            assert_eq!(crate::host::pool_balance(), base);
        }
        unsafe { allocation::drain(ctx) };
        assert_eq!((ctx.allocations.count, crate::host::pool_balance()), (0, 0));
    })
}

#[test]
fn allocation_registry_checks_resolved_identity_after_reentrant_destruction() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let d = create_owner_device(from_mut(ctx).cast(), null_mut(), 0).unwrap();
        let a = registered_surface(ctx, &mut private_allocation([1; 3]));
        let mut p = [[0; 0x24a]; 2];
        let mut items = open_items(&mut p);
        resolve_to(ctx, usize::MAX as Pvoid, 0);
        assert_eq!(
            try_open(d, &mut items, 0, 0),
            NtStatus::INVALID_PARAMETER.raw()
        );
        expect_events(1, 1, 2, 0);
        // Reenter DestroyAllocation at the second callback while the
        // first H is live. It must unpublish A without freeing H's A.
        resolve_to(ctx, a, 0);
        HANDLES.with_borrow_mut(|t| t.retire_at = 2);
        assert_eq!(
            try_open(d, &mut items, 0, 0),
            NtStatus::INVALID_PARAMETER.raw()
        );
        assert!(items[0].h_device_specific_allocation.is_null());
        assert_eq!(items[1].h_device_specific_allocation as usize, 2);
        HANDLES.with_borrow(|t| {
            assert!(!t.malformed);
            assert_eq!(
                &t.events,
                &[(0, 1, 4), (0, 2, 6), (1, COOKIE | 1, 3), (1, COOKIE | 2, 2)]
            );
        });
        assert_eq!((ctx.allocations.count, crate::host::pool_balance()), (0, 1));
        assert_eq!(unsafe { dxgk_ddi_destroy_device(d) }, 0);
        assert_eq!(crate::host::pool_balance(), 0);
    })
}

#[test]
fn allocation_reconstruction_uses_original_width_and_validates_before_mutation() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let d = create_owner_device(from_mut(ctx).cast(), null_mut(), 2).unwrap();
        let mut source = private_allocation([1; 3]);
        source[0x16] = 8;
        source[0x120] = 2;
        source[0x30..0x34].copy_from_slice(&1920u32.to_le_bytes());
        source[0x112..0x116].copy_from_slice(&12345u32.to_le_bytes());
        let a = registered_surface(ctx, &mut source);
        let mut p = [[0x57u8; 0x24a]];
        p[0][0x21] |= 0x80;
        p[0][0x16] |= 0x84;
        let mut items = open_items(&mut p);
        resolve_to(ctx, a, 0);
        for mode in [1, 2, u32::MAX] {
            let before = p;
            assert_eq!(
                try_open(d, &mut items, mode, 1),
                NtStatus::INVALID_PARAMETER.raw()
            );
            assert_eq!(p, before);
        }
        p[0][0x21] &= 0x7f;
        let before = p;
        assert_eq!(try_open(d, &mut items, 1, 0), 0);
        assert_eq!(p, before);
        try_close(d, &[items[0].h_device_specific_allocation]);
        assert_eq!(try_open(d, &mut items, 1, 1), 0);
        let h = items[0]
            .h_device_specific_allocation
            .cast::<allocation::Opening>();
        assert_eq!(unsafe { (*h).flags }, 0x3ffd);
        assert_eq!(&p[0][..0x10], &before[0][..0x10]);
        assert_eq!(allocation_word(&p[0], 0x30), 1920);
        assert_eq!(allocation_word(&p[0], 0x112), 0x57575757);
        assert_eq!(allocation_word(&p[0], 0x116), 12345);
        assert_eq!(allocation_word(&p[0], 0x11a), 0);
        assert_eq!(p[0][0x16], 8);
        assert_eq!(&p[0][0x222..], &before[0][0x222..]);
        // Leave H and A open to test adapter-level cleanup.
        unsafe { allocation::drain(ctx) };
        assert_eq!(crate::host::pool_balance(), 0);
    })
}

#[test]
fn describe_allocation_updates_exactly_seven_words_and_uses_owned_surface() {
    with_adapter(|ctx| {
        ctx.access.bind();
        for (usage, selector, alternate, flags, expected, height, den) in [
            (5u32, 0x2au32, 0u32, 0u64, 21u32, 1080u32, u32::MAX),
            (0x8015, 0x36, 0, 1 << 26, 21, 123, 0),
            (0, 0x25, 40, 1 << 52, 40, 123, 0),
            (0, 0, 129, 0, 129, 1080, 0),
            (0, 0x800, 21, 0, 0, 1080, 0),
        ] {
            let mut p = private_allocation([1; 3]);
            p[0x10..0x18].copy_from_slice(&flags.to_le_bytes());
            for (o, v) in [
                (0x20, usage),
                (0x28, selector),
                (0x2c, alternate),
                (0x30, 0),
                (0x34, 1080),
                (0x50, 60000),
                (0x54, 0),
                (0x58, 35),
                (0x5c, 16),
                (0x6a, 123),
            ] {
                p[o..o + 4].copy_from_slice(&v.to_le_bytes());
            }
            let a = registered_surface(ctx, &mut p);
            p.fill(0xcc);
            let adapter = from_mut(ctx).cast();
            let mut q = DxgkArgDescribeAllocation {
                h_allocation: a,
                width: 1,
                height: 2,
                format: 3,
                multisample_method: [4, 5],
                refresh_rate: [6, 7],
                private_driver_format_attribute: 8,
                flags: 9,
                rotation: 10,
            };
            assert_eq!(
                unsafe { dxgk_ddi_describe_allocation(adapter, from_mut(&mut q).cast()) },
                0
            );
            assert_eq!((q.width, q.height, q.format), (0, height, expected));
            if usage == 0x8015 {
                for (adapter_version, provider_version, format) in
                    [(0x2600, 0x2106, 31), (0x2106, 0x2200, 21)]
                {
                    ctx.model =
                        driver_settings::DeviceModel::existing(adapter_version, provider_version);
                    let adapter = from_mut(ctx).cast();
                    assert_eq!(
                        unsafe { dxgk_ddi_describe_allocation(adapter, from_mut(&mut q).cast()) },
                        0
                    );
                    assert_eq!(q.format, format);
                }
                ctx.model = driver_settings::DeviceModel::existing(0x2600, 0x2600);
            }
            assert_eq!(
                (q.multisample_method, q.refresh_rate),
                ([3, 0], [60000, den])
            );
            assert_eq!(
                (
                    q.h_allocation,
                    q.private_driver_format_attribute,
                    q.flags,
                    q.rotation
                ),
                (a, 8, 9, 10)
            );
            unsafe { release_allocation_record(ctx, a) };
            for bad in [null_mut(), a, usize::MAX as Pvoid] {
                q.h_allocation = bad;
                q.width = 55;
                q.height = 7;
                q.format = 0;
                assert_eq!(
                    unsafe { dxgk_ddi_describe_allocation(adapter, from_mut(&mut q).cast()) },
                    0
                );
                assert_eq!((q.width, q.height, q.format), (55, 7, 0));
            }
        }
        assert_eq!(crate::host::pool_balance(), 0);
    })
}

#[test]
fn allocation_link_lock_order_and_callback_boundaries() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let d = create_owner_device(from_mut(ctx).cast(), null_mut(), 0).unwrap();
        let a = registered_surface(ctx, &mut private_allocation([1; 3]));
        resolve_to(ctx, a, 0);
        let mut p = [[0; 0x24a]];
        let mut items = open_items(&mut p);
        crate::host::trace_begin();
        assert_eq!(try_open(d, &mut items, 0, 0), 0);
        let t = crate::host::trace_end();
        assert_eq!(t.len(), 8, "{t:x?}");
        let (backing, device, queue) = (t[1].1, t[2].1, t[3].1);
        assert!(backing != device && queue != device && queue != backing);
        assert_eq!(
            t,
            [
                (5, 1, 0),
                (1, backing, 0),
                (1, device, 0),
                (3, queue, 2),
                (4, queue, 2),
                (2, device, 0),
                (2, backing, 0),
                (6, COOKIE | 1, 0)
            ]
        );
        crate::host::trace_begin();
        try_close(d, &[items[0].h_device_specific_allocation]);
        let t = crate::host::trace_end();
        assert!(
            t.ends_with(&[
                (1, backing, 0),
                (2, backing, 0),
                (1, device, 0),
                (3, queue, 2),
                (4, queue, 2),
                (2, device, 0)
            ]),
            "{t:x?}"
        );
        assert_eq!(SpinLock::current_irql(), 0);
        unsafe { allocation::drain(ctx) };
        assert_eq!(crate::host::pool_balance(), 0);
    })
}

#[test]
fn allocation_concurrent_opens_keep_unregistered_storage_until_last_close() {
    use std::sync::mpsc;
    use std::time::Duration;
    const WORKERS: usize = 8;
    const WAIT: Duration = Duration::from_secs(10);
    with_adapter(|ctx| {
        ctx.access.bind();
        let adapter = from_mut(ctx).cast();
        let devices = [
            create_owner_device(adapter, null_mut(), 0).unwrap() as usize,
            create_owner_device(adapter, null_mut(), 0).unwrap() as usize,
        ];
        let a = registered_surface(ctx, &mut private_allocation([1; 3])) as usize;
        resolve_to(ctx, a as Pvoid, 0);
        // Share only the opaque handles. All participants have their
        // own caller buffers and dxgkrnl mock, never a Rust &mut ctx.
        let workers_balance = std::thread::scope(|scope| {
            let (ready_tx, ready_rx) = mpsc::channel();
            let mut go = std::vec::Vec::new();
            let mut workers = std::vec::Vec::new();
            for i in 0..WORKERS {
                let (tx, rx) = mpsc::channel();
                go.push(tx);
                let ready = ready_tx.clone();
                let device = devices[i % 2];
                workers.push(scope.spawn(move || {
                    let d = device as Pvoid;
                    HANDLES.with_borrow_mut(|t| t.value = a as Pvoid);
                    let mut p = [[0; 0x24a]; 2];
                    let mut items = open_items(&mut p);
                    for _ in 0..128 {
                        assert_eq!(try_open(d, &mut items, 0, 1), 0);
                        try_close(
                            d,
                            &[
                                items[1].h_device_specific_allocation,
                                items[0].h_device_specific_allocation,
                            ],
                        );
                    }
                    assert_eq!(try_open(d, &mut items, 0, 0), 0);
                    ready.send(()).unwrap();
                    rx.recv_timeout(WAIT).unwrap();
                    try_close(
                        d,
                        &[
                            items[0].h_device_specific_allocation,
                            items[1].h_device_specific_allocation,
                        ],
                    );
                    HANDLES.with_borrow(|t| assert!(!t.malformed));
                    crate::host::pool_balance()
                }));
            }
            drop(ready_tx);
            for _ in 0..WORKERS {
                ready_rx.recv_timeout(WAIT).unwrap();
            }
            let b = a as *mut allocation::Backing;
            assert_eq!(unsafe { (*b).count }, 2 * WORKERS);
            unsafe { release_allocation_record(ctx, a as Pvoid) };
            assert_eq!(unsafe { (*b).refs.count() as usize }, 2 * WORKERS);
            for tx in go {
                tx.send(()).unwrap();
            }
            workers
                .into_iter()
                .map(|w| w.join().unwrap())
                .sum::<isize>()
        });
        for d in devices {
            assert_eq!(unsafe { dxgk_ddi_destroy_device(d as Pvoid) }, 0);
        }
        assert_eq!(ctx.allocations.count, 0);
        assert_eq!(workers_balance + crate::host::pool_balance(), 0);
    })
}

#[test]
fn early_model_query_caches_the_actual_request_and_driver_caps_use_that_choice() {
    with_adapter(|ctx| {
        driver_settings::with_model(0x3200, || {
            ctx.platform.os = crate::dma::policy::Windows {
                major: 10,
                minor: 0,
                build: 26300,
            };
            ctx.physical_device_object = core::ptr::dangling_mut();
            for (v, expected) in [
                (None, 0x2000),
                (Some(0u32), 0x1000),
                (Some(0x6011), 0x2106),
                (Some(0x11007), 0x2600),
            ] {
                ctx.model = driver_settings::DeviceModel::default();
                let mut input = [0xafu8; 6];
                input[1..5].copy_from_slice(&v.unwrap_or_default().to_le_bytes());
                let mut output = [0xccu8; 6];
                let mut q = DxgkArgQueryAdapterInfo {
                    r#type: 29,
                    _pad0: 0,
                    input_data: if v.is_none() {
                        null_mut()
                    } else {
                        input[1..].as_mut_ptr().cast()
                    },
                    input_data_size: 4,
                    _pad1: 0,
                    output_data: output[1..].as_mut_ptr().cast(),
                    output_data_size: 3,
                    flags: 0,
                    h_kmd_process_handle: null_mut(),
                };
                let mut query = |q: &mut DxgkArgQueryAdapterInfo| unsafe {
                    dxgk_ddi_query_adapter_info(from_mut(ctx).cast(), q)
                };
                assert_eq!(query(&mut q), NtStatus::INVALID_PARAMETER.raw());
                assert_eq!(output, [0xcc; 6]);
                q.output_data_size = 4;
                if v.is_some() {
                    q.input_data_size = 3;
                    assert_eq!(query(&mut q), NtStatus::INVALID_PARAMETER.raw());
                    q.input_data_size = 4;
                }
                assert_eq!(query(&mut q), 0);
                assert_eq!(allocation_word(&output, 1), expected);
                input[1..5].copy_from_slice(&0x9006u32.to_le_bytes());
                q.input_data = input[1..].as_mut_ptr().cast();
                output[1..5].fill(0);
                assert_eq!(query(&mut q), 0);
                assert_eq!(allocation_word(&output, 1), expected);
                assert_eq!((output[0], output[5]), (0xcc, 0xcc));
                let mut caps = [0u8; 0x200];
                q.r#type = 1;
                q.output_data = caps.as_mut_ptr().cast();
                q.output_data_size = caps.len() as u32;
                assert_eq!(query(&mut q), 0);
                assert_eq!(allocation_word(&caps, 0x150), expected);
                assert_eq!(ctx.model.adapter(), expected);
                assert_eq!(
                    ctx.model.provider(),
                    if expected == 0x1000 { 0 } else { expected }
                );
            }
        });
    });
}

#[test]
fn device_info_preserves_callback_status_and_unwinds_startup_resources() {
    struct Info {
        status: i32,
        list: [u32; 10],
        name: [u16; 2],
    }
    unsafe extern "system" fn provide(handle: Handle, out: *mut DxgkDeviceInfo) -> i32 {
        let data = unsafe { &mut *handle.cast::<Info>() };
        let info = unsafe { &mut *out };
        info.device_registry_path = UnicodeString {
            length: 2,
            maximum_length: 4,
            buffer: data.name.as_mut_ptr(),
        };
        info.translated_resource_list = data.list.as_ptr().cast();
        info.system_memory_size = 0x10_0000_0000;
        data.status
    }
    with_adapter(|ctx| {
        let mut input = Info {
            status: NtStatus::INVALID_PARAMETER.raw(),
            list: [1, 5, 7, 1, 1, 3, 0x10000, 0, 0x1000, 0],
            name: [65, 0],
        };
        ctx.dxgk_interface.device_handle = from_mut(&mut input).cast();
        ctx.dxgk_interface.dxgk_cb_get_device_information = Some(provide);
        assert_eq!(unsafe { capture_device_info(ctx) }, input.status);
        assert_eq!(crate::host::pool_balance(), 0);
        input.status = 0x4000_0001;
        assert_eq!(unsafe { capture_device_info(ctx) }, input.status);
        input.list.fill(0);
        input.name.fill(0);
        assert_eq!(ctx.rm_server.system_memory_bytes, 0x10_0000_0000);
        unsafe { ctx.resources.decode() }.unwrap();
        let bar = ctx.resources.memory(0);
        assert_eq!((bar.physical_address, bar.size), (0x10000, 0x1000));
        assert!(unsafe { ctx.bar0_map.map_ranges(bar, Default::default(), 0) });
        assert_eq!(crate::host::pool_balance(), 3);
        unsafe {
            release_device_info(ctx);
            release_device_info(ctx)
        };
        assert_eq!(crate::host::pool_balance(), 0);
        assert!(!ctx.resources.active());
    });
}

#[test]
fn gsp_failure_aborts_before_publication_and_releases_its_mapping() {
    use nv_win_abi::{wddm::PciResourceBar, NvStatus};
    use nv_win_core::gpu::AdapterLifecycle;
    with_adapter(|ctx| {
        let base = crate::host::pool_balance();
        ctx.gsp_session = unsafe { GspRuntimeSession::alloc_uninit() };
        assert!(!ctx.gsp_session.is_null());
        let session = ctx.gsp_session;
        for marked in [0, 1, 5] {
            let expected = if marked == 0 {
                NtStatus::INSUFFICIENT_RESOURCES
            } else {
                NtStatus::UNSUCCESSFUL
            };
            ctx.marked_objects.store(marked, Ordering::Release);
            for n in [
                1,
                0x1c,
                0x1f,
                0x2f,
                0x40,
                0x51,
                0x56,
                0x63,
                0x65,
                0x10006,
                u32::MAX,
            ] {
                let bar = PciResourceBar {
                    physical_address: 0x10000,
                    size: 4096,
                    ..Default::default()
                };
                ctx.bar0_map = unsafe { MappedBar0::map(bar) }.unwrap();
                ctx.adapter.lifecycle = AdapterLifecycle::Started;
                ctx.access.bind();
                let mut calls = 0;
                let st = unsafe {
                    start_gsp(ctx, |s, io| {
                        calls += 1;
                        assert_eq!(s as *mut _, session);
                        assert_eq!(io.read32(0), 0);
                        s.shm_dma = crate::dma::DmaAllocation::alloc_coherent(4096, u64::MAX);
                        assert!(s.shm_dma.is_some());
                        Err(NvStatus(n))
                    })
                };
                assert_eq!(st, Err(expected));
                assert_eq!(calls, 1);
                assert_eq!(ctx.adapter.lifecycle, AdapterLifecycle::Stopped);
                assert!(!ctx.access.bound());
                assert_eq!(ctx.bar0_map.read32(0), u32::MAX);
                assert_eq!(ctx.marked_objects.load(Ordering::Acquire), marked);
                assert!(unsafe { (*session).shm_dma.is_none() });
                assert_eq!(crate::host::pool_balance(), base + 1);
            }
        }
        unsafe { GspRuntimeSession::destroy(session) };
        ctx.gsp_session = null_mut();
        assert_eq!(crate::host::pool_balance(), base);
    });
}

#[test]
fn gsp_start_requires_a_session_and_never_reuses_device_owned_dma() {
    with_adapter(|ctx| {
        let base = crate::host::pool_balance();
        let missing = unsafe { start_gsp(ctx, |_, _| panic!("missing session")) };
        assert_eq!(missing, Err(NtStatus::INSUFFICIENT_RESOURCES));
        ctx.gsp_session = unsafe { GspRuntimeSession::alloc_uninit() };
        assert!(!ctx.gsp_session.is_null());
        let ptr = ctx.gsp_session;
        let result = unsafe {
            start_gsp(ctx, |s, _| {
                s.shm_dma = crate::dma::DmaAllocation::alloc_coherent(4096, u64::MAX);
                s.fsp_sent = true;
                Err(nv_win_abi::NvStatus::TIMEOUT)
            })
        };
        assert_eq!(result, Err(NtStatus::INSUFFICIENT_RESOURCES));
        assert_eq!(crate::host::pool_balance(), base + 2);
        let repeated = unsafe { start_gsp(ctx, |_, _| panic!("live DMA was reused")) };
        assert_eq!(repeated, Err(NtStatus::INSUFFICIENT_RESOURCES));
        assert!(unsafe { (*ptr).shm_dma.is_some() });
        assert_eq!(crate::host::pool_balance(), base + 2);
        // The host fixture has no DMA engine.
        unsafe { (*ptr).fsp_sent = false };
        let ok = unsafe {
            start_gsp(ctx, |s, _| {
                s.release_inactive();
                s.ready = true;
                Ok(())
            })
        };
        assert_eq!(ok, Ok(()));
        assert!(unsafe { (*ptr).ready });
        assert!(!ctx.access.bound());
        unsafe {
            (*ptr).ready = false;
            GspRuntimeSession::destroy(ptr)
        };
        ctx.gsp_session = null_mut();
        assert_eq!(crate::host::pool_balance(), base);
    });
}

// 621.01 VFIO, the same 16 bytes occur in both UUID controls and the
// UMDRIVERPRIVATE reply at +15cb. Exercise the DDI rather than a codec.
#[test]
fn adapter_query_uses_registered_identity_after_each_start() {
    with_adapter(|ctx| {
        let mut out = std::vec![0x77u8; UMDRIVERPRIVATE_SIZE_621];
        for marker in [0x35, 0xc9] {
            ctx.rm_server.register_gpu(0x600, 0x9000_0000).unwrap();
            ctx.rm_server.attach_gpu();
            ctx.rm_server
                .complete_gpu_init(nv_win_abi::NvStatus::OK, [marker; 16]);
            let mut q: DxgkArgQueryAdapterInfo = unsafe { core::mem::zeroed() };
            q.r#type = QueryAdapterInfoType::UmDriverPrivate as u32;
            q.output_data = out.as_mut_ptr().cast();
            q.output_data_size = out.len() as u32;
            let status = unsafe { dxgk_ddi_query_adapter_info(from_mut(ctx).cast(), &mut q) };
            assert_eq!(status, NtStatus::SUCCESS.raw());
            assert_eq!(out[0x15cb..0x15db], [marker; 16]);
            ctx.rm_server.unregister_gpu();
        }
    });
}

#[test]
fn stop_revokes_gpu_registration_even_without_live_gsp() {
    with_adapter(|ctx| {
        ctx.rm_server.register_gpu(0x600, 0x9000_0000).unwrap();
        ctx.rm_server.attach_gpu();
        ctx.rm_server
            .complete_gpu_init(nv_win_abi::NvStatus::OK, [0x11; 16]);
        let status = unsafe { dxgk_ddi_stop_device(from_mut(ctx).cast()) };
        assert_eq!(status, NtStatus::SUCCESS.raw());
        assert_eq!(ctx.rm_server.gpu_id(), u32::MAX);
    });
}

// 1400F6871 rolls back the instance. None of the 1400F7D10 stage
// writers has run when KGSP fails in 1400F5740.
#[test]
fn early_gsp_failure_revokes_the_instance_without_publishing_a_stage_result() {
    with_adapter(|ctx| {
        use nv_win_abi::NvStatus;
        ctx.rm_server.register_gpu(0x600, 0x9000_0000).unwrap();
        ctx.rm_server.attach_gpu();
        let missing = unsafe { start_gsp(ctx, |_, _| panic!("missing session")) };
        assert_eq!(missing, Err(NtStatus::INSUFFICIENT_RESOURCES));
        let mut response = [0xa5; 8];
        response[..4].copy_from_slice(&0x600u32.to_le_bytes());
        let status = ctx
            .rm_server
            .dispatch_control_params(None, 0, 0, 0x203, &mut response);
        assert_eq!(status, NvStatus(0x40));
        assert_eq!(response[4..], [0xa5; 4]);
        let mut ids = [0; 128];
        assert_eq!(
            ctx.rm_server
                .dispatch_control_params(None, 0, 0, 0x201, &mut ids),
            NvStatus::OK
        );
        assert_eq!(ids, [0xff; 128]);
    });
}

#[test]
fn id_list_controls_retain_inputs_and_release_temporary_storage() {
    use nv_win_abi::NvStatus;
    with_adapter(|ctx| {
        let initial = crate::host::pool_balance();
        let rm = &mut ctx.rm_server;
        rm_pool::initialize(rm);
        rm.register_gpu(0x600, 0x8000_0000).unwrap();
        for instance in [false, true] {
            if instance {
                rm.attach_gpu();
            }
            for (op, len) in [(0x215, 132usize), (0x216, 128), (0x289, 4)] {
                let mut data = [0xff; 132];
                data[128..].fill(0xa5);
                let mut query = |first: u32, expected: NvStatus| {
                    data[..4].copy_from_slice(&first.to_le_bytes());
                    let before = data;
                    assert_eq!(
                        rm.dispatch_control_params(None, 0, 0, op, &mut data[..len]),
                        expected
                    );
                    assert_eq!(data, before);
                    assert_eq!(crate::host::pool_balance(), initial);
                };
                crate::host::fail_next_allocation();
                if op != 0x289 {
                    query(0xffff, NvStatus::OK);
                }
                query(u32::MAX, NvStatus(0x51));
                query(0x700, NvStatus::INVALID_ARGUMENT);
                query(
                    0x600,
                    if op == 0x216 && !instance {
                        NvStatus::INVALID_ARGUMENT
                    } else {
                        NvStatus::OK
                    },
                );
                query(
                    u32::MAX,
                    if op == 0x289 {
                        NvStatus::INVALID_ARGUMENT
                    } else {
                        NvStatus::OK
                    },
                );
                query(
                    0xffff,
                    if op == 0x289 {
                        NvStatus::INVALID_ARGUMENT
                    } else {
                        NvStatus::OK
                    },
                );
            }
        }
    });
}

#[test]
fn device_group_lifetime_on_probe_and_firmware_failures() {
    use nv_win_abi::NvStatus;
    with_adapter(|ctx| {
        let initial = crate::host::pool_balance();
        rm_pool::initialize(&mut ctx.rm_server);
        ctx.rm_server.register_gpu(0x600, 0).unwrap();
        crate::host::fail_next_allocation();
        assert_eq!(
            ctx.device_group.begin(&mut ctx.rm_server),
            Err(NvStatus(0x51))
        );
        assert_eq!(ctx.rm_server.device_groups().active(), 0);
        assert_eq!(crate::host::pool_balance(), initial);
        for path in 0..3 {
            let i = ctx.device_group.begin(&mut ctx.rm_server).unwrap();
            assert_eq!(i, 0);
            assert_eq!(crate::host::pool_balance(), initial + 1);
            assert_eq!(ctx.rm_server.device_groups().active(), 1);
            assert_eq!(ctx.rm_server.device_groups().membership(i), Some(1));
            assert_eq!(
                ctx.device_group.begin(&mut ctx.rm_server),
                Err(NvStatus::STATE_IN_USE)
            );
            if path == 0 {
                unsafe { release_device_info(ctx) };
            } else {
                ctx.rm_server.attach_instance(i);
                if path == 1 {
                    assert_eq!(
                        unsafe { start_gsp(ctx, |_, _| panic!("missing session")) },
                        Err(NtStatus::INSUFFICIENT_RESOURCES)
                    );
                } else {
                    ctx.rm_server.complete_gpu_init(NvStatus::OK, [4; 16]);
                    assert_eq!(
                        unsafe { dxgk_ddi_stop_device(from_mut(ctx).cast()) },
                        NtStatus::SUCCESS.raw()
                    );
                }
            }
            assert_eq!(
                ctx.rm_server.gpu_id(),
                if path == 2 { u32::MAX } else { 0x600 }
            );
            assert_eq!(ctx.rm_server.device_groups().count(), 0);
            assert_eq!(ctx.rm_server.device_groups().membership(i), Some(0));
            assert_eq!(ctx.rm_server.device_groups().active(), 0);
            assert_eq!(crate::host::pool_balance(), initial);
            unsafe { release_device_info(ctx) };
            assert_eq!(crate::host::pool_balance(), initial);
        }
    });
}

#[test]
fn existing_system_memory_uses_os_build_before_allocation_publication() {
    with_adapter(|ctx| {
        for tag in [0x4e56_4458u32, 0x4e56_474c] {
            for (attrs, usage, selectors) in
                [(0, 0, [1, 1, 1]), (2, 0, [3, 3, 1]), (0, 4, [3, 3, 1])]
            {
                ctx.platform.os.major = 10;
                ctx.platform.os.build = 17069;
                let mut p = private_allocation(selectors);
                p[12..16].copy_from_slice(&tag.to_le_bytes());
                p[0x10] = attrs;
                p[0x13] = 1;
                p[0x20] = usage;
                let saved = p;
                let mut info: DxgkAllocationInfo = unsafe { core::mem::zeroed() };
                info.private_driver_data_size = p.len() as u32;
                info.p_private_driver_data = p.as_mut_ptr().cast();
                info.flags = 0x100;
                let result = unsafe { create_allocation_record(ctx, &mut info) };
                if result.is_ok() {
                    unsafe { release_allocation_record(ctx, info.h_allocation) };
                }
                assert_eq!(result, Err(NtStatus::INVALID_PARAMETER));
                assert!(info.h_allocation.is_null());
                assert_eq!(info.flags, 0x100);
                assert_eq!(info.p_private_driver_data, p.as_mut_ptr().cast());
                assert_eq!(p, saved);
            }
        }
    });
}

#[test]
fn allocation_placement_uses_provider_instead_of_adapter_version() {
    with_adapter(|ctx| {
        for (adapter, provider, attrs, usage, expected) in [
            (0x3000, 0x2fff, 0u64, 4u32, 1u8),
            (0x2fff, 0x3000, 0, 4, 2),
            (0x3000, 0x3000, 0x800, 4, 1),
            (0x3000, 0x2fff, 0, 0x0100_0014, 2),
            (0x3000, 0x2fff, 0, 0x0104_0014, 1),
        ] {
            ctx.model = driver_settings::DeviceModel::existing(adapter, provider);
            let mut p = private_allocation([2, 2, 2]);
            p[0x10..0x18].copy_from_slice(&attrs.to_le_bytes());
            p[0x20..0x24].copy_from_slice(&usage.to_le_bytes());
            let mut info: DxgkAllocationInfo = unsafe { core::mem::zeroed() };
            info.private_driver_data_size = p.len() as u32;
            info.p_private_driver_data = p.as_mut_ptr().cast();
            unsafe { create_allocation_record(ctx, &mut info) }.unwrap();
            unsafe { release_allocation_record(ctx, info.h_allocation) };
            let mask = if expected == 1 { 2 } else { 1 };
            assert_eq!(
                (
                    info.supported_read_segment_set,
                    info.supported_write_segment_set
                ),
                (mask, mask)
            );
            assert_eq!([p[0x72], p[0x76], p[0x7a]], [expected; 3]);
        }
    });
}

fn build_paging_callback(ctx: &mut WddmAdapterContext, q: &mut DxgkArgBuildPagingBuffer) -> i32 {
    unsafe { dxgk_ddi_build_paging_buffer(from_mut(ctx).cast(), from_mut(q).cast()) }
}

fn residency_case(run: impl FnOnce(&mut WddmAdapterContext, &mut DxgkArgBuildPagingBuffer) + Send) {
    with_adapter(move |ctx| {
        ctx.access.bind();
        let mut c = context(ctx);
        c.node_ordinal = 2;
        let mut private = private_allocation([2; 3]);
        private[0x112..0x116].copy_from_slice(&0x5000u32.to_le_bytes());
        private[0xe6..0xee].copy_from_slice(&0x1234_5678_abcdef01u64.to_le_bytes());
        let mut info = from_private(&mut private);
        unsafe { create_allocation_record(ctx, &mut info) }.unwrap();
        let mut arg: DxgkArgBuildPagingBuffer = unsafe { core::mem::zeroed() };
        #[repr(align(4096))]
        struct Page([u8; 4096]);
        let mut dma = Page([0; 4096]);
        let mut data = [0u64; paging::PRIVATE_SIZE / 8];
        arg.p_dma_buffer = dma.0.as_mut_ptr().cast();
        arg.dma_size = dma.0.len() as u32;
        arg.p_dma_buffer_private_data = data.as_mut_ptr().cast();
        arg.dma_buffer_private_data_size = paging::PRIVATE_SIZE as u32;
        arg.dma_buffer_gpu_va = 0x400000;
        arg.operation = 15;
        arg.h_system_context = from_mut(&mut c).cast();
        arg.payload[0] = info.h_allocation as u64;
        arg.payload[1] = 2;
        arg.payload[2] = 0x4000;
        run(ctx, &mut arg);
        unsafe { release_allocation_record(ctx, info.h_allocation) };
    });
}

#[test]
fn residency_followup_consumes_pages_even_without_dma() {
    residency_case(|ctx, q| {
        q.multipass_offset = 6;
        assert_eq!(build_paging_callback(ctx, q), 0);
        assert_eq!(q.multipass_offset, 11);
        assert_eq!(build_paging_callback(ctx, q), 0);
        assert_eq!(q.multipass_offset, 11);
    });
}

fn reopened_address(ctx: &mut WddmAdapterContext, a: Pvoid) -> u64 {
    let d = create_owner_device(from_mut(ctx).cast(), null_mut(), 0).unwrap();
    resolve_to(ctx, a, 0);
    let mut p = [[0u8; 0x24a]];
    let mut items = open_items(&mut p);
    assert_eq!(try_open(d, &mut items, 0, 1), 0);
    try_close(d, &[items[0].h_device_specific_allocation]);
    assert_eq!(unsafe { dxgk_ddi_destroy_device(d) }, 0);
    u64::from_le_bytes(p[0][0xe6..0xee].try_into().unwrap())
}

#[test]
fn residency_registration_survives_eviction_in_reopened_descriptor() {
    residency_case(|ctx, q| {
        let a = q.payload[0] as Pvoid;
        let before = reopened_address(ctx, a);
        q.payload[2] = 0x2_0000_4000;
        q.payload[3] = 1;
        let p = q.p_dma_buffer;
        let capacity = q.dma_size;
        let reg = build_paging_callback(ctx, q);
        let active = unsafe { allocation::registration(ctx, a) }.unwrap();
        let registered = reopened_address(ctx, a);
        let mid = q.multipass_offset;
        q.multipass_offset = 0;
        q.payload[3] = 0;
        let release = build_paging_callback(ctx, q);
        let evicted = reopened_address(ctx, a);
        let inactive = unsafe { allocation::registration(ctx, a) }.unwrap();
        assert_eq!(
            (active.address, active.members, active.segment),
            ([q.payload[2]; 2], 1, 2)
        );
        assert_eq!(
            (inactive.address, inactive.members, inactive.segment),
            ([0; 2], 0, 15)
        );
        assert_eq!(before, 0x1234_5678_abcdef01);
        assert_eq!((reg, release), (0, 0));
        assert_eq!((registered, evicted), (q.payload[2], q.payload[2]));
        assert_eq!((mid, q.multipass_offset), (10, 10));
        assert_eq!((q.p_dma_buffer, q.dma_size), (p, capacity));
        assert_eq!(
            unsafe { (*a.cast::<allocation::Backing>()).refs.count() },
            2
        );
    });
}

#[test]
fn residency_rejection_drops_lookup_pin_without_publishing_state() {
    residency_case(|ctx, q| {
        let a = q.payload[0] as Pvoid;
        let b = a.cast::<allocation::Backing>();
        let initial = unsafe { allocation::registration(ctx, a) }.unwrap();
        q.multipass_offset = 1;
        q.payload[3] = 1;
        crate::host::set_irql(2);
        let failed = build_paging_callback(ctx, q);
        crate::host::set_irql(0);
        assert_eq!(failed, NtStatus::UNSUCCESSFUL.raw());
        assert_eq!(unsafe { (*b).refs.count() }, 2);
        let d = create_owner_device(from_mut(ctx).cast(), null_mut(), 0).unwrap();
        resolve_to(ctx, a, 0);
        let mut p = [[0; 0x24a]];
        let mut items = open_items(&mut p);
        assert_eq!(try_open(d, &mut items, 0, 0), 0);
        assert_eq!(build_paging_callback(ctx, q), NtStatus::NOT_SUPPORTED.raw());
        assert_eq!(q.multipass_offset, 1);
        assert_eq!(unsafe { allocation::registration(ctx, a) }, Some(initial));
        assert_eq!(unsafe { (*b).refs.count() }, 3);
        unsafe { release_allocation_record(ctx, a) };
        assert_eq!(
            build_paging_callback(ctx, q),
            NtStatus::INVALID_PARAMETER.raw()
        );
        assert_eq!(q.multipass_offset, 1);
        assert_eq!(unsafe { (*b).refs.count() }, 1);
        try_close(d, &[items[0].h_device_specific_allocation]);
        assert_eq!(unsafe { dxgk_ddi_destroy_device(d) }, 0);
        assert!(unsafe { allocation::registration(ctx, a) }.is_none());
        assert_eq!(crate::host::pool_balance(), 0);
    });
}

#[test]
fn residency_registration_rejects_foreign_context_before_lookup() {
    residency_case(|ctx, q| {
        let mut other = context(ctx);
        let original = q.h_system_context;
        q.payload[3] = 1;
        for member in [0, 1] {
            other.adapter = if member == 0 {
                null_mut()
            } else {
                from_mut(ctx)
            };
            other.physical_adapter = member;
            q.h_system_context = from_mut(&mut other).cast();
            assert_eq!(
                build_paging_callback(ctx, q),
                NtStatus::INVALID_PARAMETER.raw()
            );
            assert_eq!(q.multipass_offset, 0);
        }
        q.h_system_context = original;
        assert_eq!(build_paging_callback(ctx, q), 0);
        assert_eq!(q.multipass_offset, 10);
    });
}

#[repr(align(4096))]
struct PagingBytes([u32; 1024]);

fn build_args(
    dma: &mut PagingBytes,
    data: &mut [u8; paging::PRIVATE_SIZE],
    c: &mut WddmContextWrapper,
    op: u32,
) -> DxgkArgBuildPagingBuffer {
    let mut q: DxgkArgBuildPagingBuffer = unsafe { core::mem::zeroed() };
    q.h_system_context = from_mut(c).cast();
    q.p_dma_buffer = dma.0.as_mut_ptr().cast();
    q.dma_size = 4096;
    q.p_dma_buffer_private_data = data.as_mut_ptr().cast();
    q.dma_buffer_private_data_size = data.len() as u32;
    q.dma_buffer_gpu_va = 0x400000;
    q.operation = op;
    q
}

fn private_word(data: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(data[at..at + 4].try_into().unwrap())
}

#[test]
fn paging_signals_cross_both_callbacks_with_zero_private_used() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        ctx.hw_exec = unsafe { HwExecManager::alloc_uninit() };
        assert!(!ctx.hw_exec.is_null());
        ctx.preemption_caps.update_architecture(0x1b0, 2);
        let mut c = context(ctx);
        c.node_ordinal = 2;
        c.policy.class = 0;
        let mut page = PagingBytes([0; 1024]);
        let mut data = [0xa5; paging::PRIVATE_SIZE];
        let mut q = build_args(&mut page, &mut data, &mut c, 16);
        let mut writes = [[0u32; 4]; 3];
        for (i, write) in writes.iter_mut().enumerate() {
            // VidMm supplies the same origin with a new cursor.
            q.dma_buffer_write_offset = i as u32 * 28;
            q.dma_size = 4096 - q.dma_buffer_write_offset;
            q.payload[0] = 0x1_0040_0000 + 8 * i as u64;
            q.payload[1] = 0x2_0000_0001 + i as u64;
            assert_eq!(build_paging_callback(ctx, &mut q), 0);
            assert_eq!(q.dma_size, 4096 - i as u32 * 28);
            assert_eq!(
                q.p_dma_buffer as usize - page.0.as_ptr() as usize,
                (i + 1) * 28
            );
            assert_eq!(q.p_dma_buffer_private_data, data.as_mut_ptr().cast());
            assert_eq!(q.dma_buffer_private_data_size, paging::PRIVATE_SIZE as u32);
            *write = [4, 0xf0, 0x388, 0x39c].map(|at| private_word(&data, at));
        }
        let mut s: DxgkArgSubmitCommandVirtual = unsafe { core::mem::zeroed() };
        s.h_context = q.h_system_context;
        s.dma_buffer_virtual_address = q.dma_buffer_gpu_va;
        s.dma_buffer_size = 84;
        s.dma_buffer_private_data = q.p_dma_buffer_private_data;
        s.flags = 1;
        s.submission_fence_id = 49;
        s.node_ordinal = 2;
        let lane = gp_lane(2, 0).unwrap();
        ctx.lanes[lane].submitted.store(48, Ordering::Release);
        ctx.lanes[lane].completed.store(48, Ordering::Release);
        let submit = unsafe {
            dxgk_ddi_submit_command_virtual(from_mut(ctx).cast(), from_mut(&mut s).cast())
        };
        let record = ctx.d3d_q[0].pre_n;
        let entries: [u64; 3] = ctx.d3d_q[0].pre_gp[..3].try_into().unwrap();
        unsafe { service_deferred_submissions(ctx) };
        unsafe { ExFreePoolWithTag(ctx.hw_exec.cast(), NVWIN_POOL_TAG) };
        ctx.hw_exec = null_mut();
        assert_eq!(submit, 0);
        assert_eq!(record, 3);
        assert_eq!(entries, [0, 28, 56].map(|i| (7u64 << 42) | (0x400000 + i)));
        assert_eq!(ctx.lanes[lane].completed.load(Ordering::Acquire), 48);
        assert!(trace.packets.is_empty());
        assert_eq!(
            writes,
            [[28, 1, 0x4000, 1], [28, 2, 0x4000, 2], [28, 3, 0x4000, 3]]
        );
        for (i, words) in page.0[..21].chunks_exact(7).enumerate() {
            assert_eq!(
                words,
                [
                    0x20048090,
                    1,
                    0x400000 + 8 * i as u32,
                    1 + i as u32,
                    2,
                    0x200180c0,
                    0x0800004c
                ]
            );
        }
    })
}

#[test]
fn paging_failed_first_signal_initializes_private_state_without_advancing_sequence() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let mut c = context(ctx);
        c.node_ordinal = 2;
        let mut page = PagingBytes([0xa5; 1024]);
        let mut data = [0x5a; paging::PRIVATE_SIZE];
        let mut q = build_args(&mut page, &mut data, &mut c, 16);
        q.payload[0] = 0x800000;
        q.payload[1] = 7;
        let start = q.p_dma_buffer;
        q.dma_size = 40;
        assert_eq!(build_paging_callback(ctx, &mut q) as u32, 0xc01e0001);
        assert_eq!(q.p_dma_buffer, start);
        assert_eq!(page.0, [0xa5; 1024]);
        assert_eq!(
            [0, 4, 0x38, 0xf0, 0x388, 0x39c].map(|i| private_word(&data, i)),
            [0, 0, 0x400000, 0, 0x4000, 1]
        );
        q.dma_size = 44;
        assert_eq!(build_paging_callback(ctx, &mut q), 0);
        assert_eq!(private_word(&data, 0x39c), 1);
    })
}

// Controlled channel observations, never a real hardware submission. The
// same private block is reused and then overwritten before retirement.
#[test]
fn paging_retirement_uses_both_private_snapshots_before_coalescing_dpc_requests() {
    with_adapter(|ctx| {
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        ctx.hw_exec = unsafe { HwExecManager::alloc_uninit() };
        assert!(!ctx.hw_exec.is_null());
        let mut c = context(ctx);
        c.policy.class = 0;
        c.node_ordinal = 2;
        let lane = 16;
        let mut p = [0u8; paging::PRIVATE_SIZE];
        for fence in [49, 55] {
            assert_eq!(enqueue_paging_fill(ctx, &mut c, &mut p, fence), 0);
        }
        p.fill(0x5a);
        // Isolate the production retirement code from channel dispatch.
        let mut semaphore = 48u64;
        let hw = unsafe { &mut *ctx.hw_exec };
        let ch = &mut hw.channels[0];
        ch.node_ordinal = 2;
        ch.chan_handle = 1;
        ch.context_handle = c.handle;
        ch.in_use = true;
        ch.ready = true;
        ch.sem_cpu_va
            .store(from_mut(&mut semaphore) as u64, Ordering::Release);
        ch.submitted_fence.store(55, Ordering::Release);
        ch.notified_fence.store(48, Ordering::Release);
        let records = &mut ctx.tracking[lane];
        for ticket in 0..2 {
            assert!(records.begin_issue(ticket, 1, 7));
            assert!(records.end_issue(ticket, false));
        }
        crate::host::trace_begin();
        retire_submissions(
            CompletionTarget {
                interface: &ctx.dxgk_interface,
                dpc: &ctx.dpc,
                lane: &ctx.lanes[lane],
                index: lane,
                emulator: ctx.emulator,
            },
            records,
            Some(hw),
            &mut ctx.paging_batches.progress,
            &ctx.paging_events,
        );
        assert_eq!(records.outstanding(), 2);
        assert_eq!(ctx.paging_batches.progress.completed, [0; 8]);
        hw.channels[0].notified_fence.store(55, Ordering::Release);
        retire_submissions(
            CompletionTarget {
                interface: &ctx.dxgk_interface,
                dpc: &ctx.dpc,
                lane: &ctx.lanes[lane],
                index: lane,
                emulator: ctx.emulator,
            },
            records,
            Some(hw),
            &mut ctx.paging_batches.progress,
            &ctx.paging_events,
        );
        assert_eq!(trace.packets, [[1, 49, 2, 0, 0, 0], [1, 55, 2, 0, 0, 0]]);
        assert_eq!(trace.dpcs, 1);
        let calls = crate::host::trace_end();
        unsafe { ExFreePoolWithTag(ctx.hw_exec.cast(), NVWIN_POOL_TAG) };
        ctx.hw_exec = null_mut();
        assert_eq!(records.outstanding(), 0);
        assert_eq!(records.cursors().fence, 55);
        assert_eq!(
            ctx.paging_batches.progress.completed,
            [2, 0, 0, 0, 0, 0, 0, 0]
        );
        let events: std::vec::Vec<_> = calls.iter().filter(|r| r.0 == 7).collect();
        // High sequence 1 then 2. Cleanup for 1 sees 2, raises both
        // events and writes 1. Cleanup for 2 sees 1 and raises only one.
        assert_eq!(events.len(), 3);
        assert_eq!(events[0].1, events[2].1);
        assert_ne!(events[0].1, events[1].1);
    });
}

unsafe extern "system" fn dpc_notify(handle: Handle) {
    unsafe { (*handle.cast::<InterruptTrace>()).delivered += 1 };
}
unsafe extern "system" fn already_queued(handle: Handle) -> u8 {
    unsafe { (*handle.cast::<InterruptTrace>()).dpcs += 1 };
    0
}
fn invoke_dpc(ctx: &mut WddmAdapterContext) {
    crate::host::set_irql(2);
    unsafe { dxgk_ddi_dpc_routine(from_mut(ctx).cast()) };
    crate::host::set_irql(0);
}
fn stage_completion(ctx: &mut WddmAdapterContext, index: usize, fence: u32, finished: bool) -> u32 {
    let lane = &ctx.lanes[index];
    let records = &mut ctx.tracking[index];
    let seq = records.cursors().submitted.wrapping_add(1);
    let ticket = accept_submission(lane, records, seq, fence, 7, true);
    assert!(records.begin_issue(ticket, 1, 10));
    assert!(records.end_issue(ticket, finished));
    ticket
}
fn run_completion(ctx: &mut WddmAdapterContext, index: usize) {
    let _lock = unsafe { ctx.state_lock.lock_raise_to_dpc() };
    retire_submissions(
        CompletionTarget {
            interface: &ctx.dxgk_interface,
            dpc: &ctx.dpc,
            lane: &ctx.lanes[index],
            index,
            emulator: ctx.emulator,
        },
        &mut ctx.tracking[index],
        unsafe { ctx.hw_exec.as_ref() },
        &mut ctx.paging_batches.progress,
        &ctx.paging_events,
    );
}
fn emit_fence(ctx: &mut WddmAdapterContext, node: u32, fence: u32) {
    let i = gp_lane(node, 0).unwrap();
    stage_completion(ctx, i, fence, true);
    run_completion(ctx, i);
}

#[test]
fn dpc_requires_a_delivered_interrupt_and_only_consumes_it_once() {
    with_adapter(|ctx| {
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        ctx.dxgk_interface.dxgk_cb_notify_dpc = Some(dpc_notify);
        invoke_dpc(ctx);
        let idle = trace.delivered;
        trace.fail_sync = true;
        emit_fence(ctx, 0, 1);
        invoke_dpc(ctx);
        let failed = trace.delivered;
        trace.fail_sync = false;
        run_completion(ctx, 0);
        emit_fence(ctx, 2, 49);
        invoke_dpc(ctx);
        let first = trace.delivered;
        invoke_dpc(ctx);
        assert_eq!(trace.dpcs, 2);
        assert_eq!((idle, failed, first, trace.delivered), (0, 0, 1, 1));
        assert_eq!(ctx.wddm_state.dpcs_completed, 1);
    });
}

#[test]
fn preempt_and_dma_updates_retain_pending_when_queue_reports_false() {
    with_adapter(|ctx| {
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        ctx.dxgk_interface.dxgk_cb_notify_dpc = Some(dpc_notify);
        ctx.dxgk_interface.dxgk_cb_queue_dpc = Some(already_queued);
        submit_preempt(ctx, 0, 3);
        invoke_dpc(ctx);
        let preempted = trace.delivered;
        emit_fence(ctx, 2, 49);
        invoke_dpc(ctx);
        let completed = trace.delivered;
        invoke_dpc(ctx);
        assert_eq!((trace.packets.len(), trace.dpcs), (2, 2));
        assert_eq!((preempted, completed, trace.delivered), (1, 2, 2));
    });
}

#[test]
fn dpc_suppression_retains_the_pending_report_for_an_eligible_pass() {
    with_adapter(|ctx| {
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        ctx.dxgk_interface.dxgk_cb_notify_dpc = Some(dpc_notify);
        emit_fence(ctx, 0, 2);
        for (phase, reason) in [(2, 1), (3, 1), (1, 2), (2, 2), (2, 3), (3, 3)] {
            ctx.access = Access::new(true, phase, reason, 0);
            invoke_dpc(ctx);
        }
        let suppressed = trace.delivered;
        ctx.access = Access::new(true, 3, 2, 0);
        invoke_dpc(ctx);
        assert_eq!((suppressed, trace.delivered), (0, 1));
    });
}

#[test]
fn virtual_fill_null_allocation_emits_two_passes_and_advances_only_once() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let mut c = context(ctx);
        c.node_ordinal = 2;
        let mut page = PagingBytes([0x5a5a5a5a; 1024]);
        let mut p = [0xa5; paging::PRIVATE_SIZE];
        let mut q = build_args(&mut page, &mut p, &mut c, 9);
        q.payload[2] = 4096;
        q.payload[3] = 0x44332211;
        q.payload[4] = 0x1_0040_0000;
        let start = q.p_dma_buffer;
        let result = build_paging_callback(ctx, &mut q);
        let used = q.p_dma_buffer as usize - start as usize;
        assert_eq!((result, used, q.multipass_offset), (0, 168, 2));
        assert_eq!(&page.0[6..9], &[0x3e088889, 0x3e4ccccd, 0x03336654]);
        assert_eq!(&page.0[27..30], &[0x3e888889, 0x3d888889, 0x03335466]);
        assert_eq!((page.0[17], page.0[38], page.0[42]), (256, 256, 0x5a5a5a5a));
        assert_eq!((private_word(&p, 4), private_word(&p, 0xf0)), (168, 1));
        q.dma_buffer_write_offset = 168;
        assert_eq!(build_paging_callback(ctx, &mut q), 0);
        assert_eq!(
            (q.p_dma_buffer as usize - start as usize, q.multipass_offset),
            (168, 2)
        );
        assert_eq!((private_word(&p, 0x39c), private_word(&p, 0xf0)), (2, 1));
    });
}

#[test]
fn virtual_fill_uses_the_normalized_unit_and_stored_private_format() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let mut c = context(ctx);
        c.node_ordinal = 2;
        let mut page = PagingBytes([0; 1024]);
        let mut p = [0u8; paging::PRIVATE_SIZE];
        for (width, fmt, constant, control, columns) in [
            (0, 0, 0, 4, 4096),
            (2, 0, 0, 0x10004, 2048),
            (4, 10, 0x44332200, 0x30004, 1024),
            (8, 0x2a, 0x33002200, 0x1130054, 512),
        ] {
            let mut input = private_allocation([2; 3]);
            input[0x6e] = width;
            input[0x28] = fmt;
            let a = registered_surface(ctx, &mut input);
            input.fill(0xee);
            let mut q = build_args(&mut page, &mut p, &mut c, 9);
            q.payload[0] = a as u64;
            q.payload[2] = 4096;
            q.payload[3] = 0x44332211;
            q.payload[4] = 0x100400000;
            let status = build_paging_callback(ctx, &mut q);
            unsafe { release_allocation_record(ctx, a) };
            assert_eq!(
                (status, page.0[6], page.0[8], page.0[17], q.multipass_offset),
                (0, constant, control, columns, 2)
            );
        }
    });
}

#[test]
fn virtual_fill_uses_allocated_span_and_distinct_raw_extent_across_retry() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let mut c = context(ctx);
        c.node_ordinal = 2;
        let mut page = PagingBytes([0; 1024]);
        let mut p = [0u8; paging::PRIVATE_SIZE];
        let mut input = private_allocation([2; 3]);
        input[0x6e] = 4;
        input[0x112..0x116].copy_from_slice(&0x1800u32.to_le_bytes());
        let a = registered_surface(ctx, &mut input);
        let mut q = build_args(&mut page, &mut p, &mut c, 9);
        q.payload[0] = a as u64;
        q.payload[1] = 0x2000;
        q.payload[2] = 0x2000;
        q.payload[4] = 0x100400000;
        q.dma_size = 1024;
        let start = q.p_dma_buffer;
        assert_eq!(build_paging_callback(ctx, &mut q), 0xc01e0001u32 as i32);
        assert_eq!(
            (q.p_dma_buffer, q.multipass_offset, private_word(&p, 0x39c)),
            (start, 0, 1)
        );
        q.dma_size = 4096;
        let status = build_paging_callback(ctx, &mut q);
        unsafe { release_allocation_record(ctx, a) };
        assert_eq!(
            (
                status,
                q.multipass_offset,
                page.0[2],
                page.0[15],
                page.0[17]
            ),
            (0, 4, 0x400000, 0x1800, 0x600)
        );
    });
}

#[test]
fn virtual_fill_discard_releases_both_charge_and_active_pair_once() {
    residency_case(|ctx, q| {
        let a = q.payload[0] as Pvoid;
        q.payload[3] = 1;
        assert_eq!(build_paging_callback(ctx, q), 0);
        let start = q.p_dma_buffer;
        let active = unsafe { allocation::registration(ctx, a) }.unwrap();
        q.operation = 9;
        q.payload[1] = 0;
        q.payload[2] = 4096;
        q.payload[3] = 0;
        q.payload[4] = 0x100400000;
        q.multipass_offset = 0;
        q.dma_size = 1024;
        for _ in 0..2 {
            assert_eq!(build_paging_callback(ctx, q), 0xc01e0001u32 as i32);
            assert_eq!((q.p_dma_buffer, q.multipass_offset), (start, 0));
            assert_eq!(ctx.allocations.bytes.current, 0x5000);
        }
        q.operation = 2;
        q.multipass_offset = 19;
        for _ in 0..2 {
            assert_eq!(build_paging_callback(ctx, q), 0);
            assert_eq!(q.multipass_offset, 19);
            let r = unsafe { allocation::registration(ctx, a) }.unwrap();
            assert_eq!(
                (
                    ctx.allocations.bytes.current,
                    r.members,
                    r.segment,
                    r.address,
                    r.cached
                ),
                (0, 0, 15, [0; 2], active.cached)
            );
        }
        assert_eq!(ctx.allocations.bytes.outgoing_count, 0);
    });
}

#[test]
fn virtual_fill_debit_waits_for_the_last_open_reference() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let d = create_owner_device(from_mut(ctx).cast(), null_mut(), 0).unwrap();
        let a = registered_surface(ctx, &mut private_allocation([2; 3]));
        resolve_to(ctx, a, 0);
        let mut p = [[0u8; 0x24a]; 2];
        let mut items = open_items(&mut p);
        assert_eq!(try_open(d, &mut items, 0, 0), 0);
        expect_events(2, 2, 2, 2);
        let handles = items.map(|v| v.h_device_specific_allocation);
        let mut c = context(ctx);
        c.node_ordinal = 2;
        let mut page = PagingBytes([0; 1024]);
        let mut private = [0; paging::PRIVATE_SIZE];
        let mut q = build_args(&mut page, &mut private, &mut c, 9);
        q.payload[0] = a as u64;
        q.payload[2] = 4096;
        q.payload[4] = 0x100400000;
        assert_eq!(build_paging_callback(ctx, &mut q), 0);
        assert_eq!(ctx.allocations.bytes.current, 4096);
        unsafe { release_allocation_record(ctx, a) };
        assert_eq!(
            (ctx.allocations.count, ctx.allocations.bytes.current),
            (0, 4096)
        );
        try_close(d, &handles[..1]);
        assert_eq!(ctx.allocations.bytes.current, 4096);
        try_close(d, &handles[1..]);
        assert_eq!(ctx.allocations.bytes.current, 0);
        assert_eq!(unsafe { dxgk_ddi_destroy_device(d) }, 0);
        assert_eq!(crate::host::pool_balance(), 0);
    });
}

#[test]
fn manager_dispatch_rearms_the_same_event_after_short_and_rejected_requests() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let mut c = context(ctx);
        c.node_ordinal = 2;
        let mut page = PagingBytes([0; 1024]);
        let mut private = [0; paging::PRIVATE_SIZE];
        let mut q = build_args(&mut page, &mut private, &mut c, 16);
        q.payload[0] = 0x400000;
        let mut identity = None;
        for (op, capacity, rc) in [
            (16, 40, 0xc01e0001u32),
            (2, 0, 0),
            (14, 4, 0),
            (0xffffffff, 8, 0),
            (16, 4096, 0),
        ] {
            q.operation = op;
            q.dma_size = capacity;
            if op == 2 {
                q.payload[0] = 0;
            } else {
                q.payload[0] = 0x400000;
            }
            crate::host::trace_begin();
            let result = build_paging_callback(ctx, &mut q);
            let events = crate::host::trace_end();
            assert_eq!(result as u32, rc);
            assert_eq!(
                events.iter().map(|e| e.0).collect::<std::vec::Vec<_>>(),
                [1, 1, 8, 2, 2]
            );
            assert!(events.iter().all(|e| e.2 == 0));
            assert_eq!(events[0].1, events[4].1);
            assert_eq!(events[1].1, events[3].1);
            assert_ne!(events[0].1, events[1].1);
            assert_eq!(*identity.get_or_insert(events[2].1), events[2].1);
        }
        crate::host::trace_begin();
        ctx.paging_events.signal(paging::completion::Event::Ready);
        let events = crate::host::trace_end();
        assert_eq!(events, [(7, identity.unwrap(), 0)]);
    });
}

#[test]
fn manager_dispatch_gates_precede_header_changes_and_waits() {
    with_adapter(|ctx| {
        let mut c = context(ctx);
        c.node_ordinal = 2;
        for (bound, phase, has_context) in [
            (false, 0, true),
            (true, 1, true),
            (true, 2, true),
            (true, 3, true),
            (true, 0, false),
        ] {
            ctx.access = Access::new(bound, phase, 0, 0);
            let mut page = PagingBytes([0; 1024]);
            let mut private = [0x55; paging::PRIVATE_SIZE];
            let mut q = build_args(&mut page, &mut private, &mut c, 16);
            q.payload[0] = 0x400000;
            if !has_context {
                q.h_system_context = null_mut();
            }
            let initial = (q.p_dma_buffer, q.dma_size);
            crate::host::trace_begin();
            let result = build_paging_callback(ctx, &mut q);
            let events = crate::host::trace_end();
            assert_eq!(result, 0);
            assert_eq!((q.p_dma_buffer, q.dma_size), initial);
            assert!(private.iter().all(|b| *b == 0x55));
            assert!(events.is_empty());
        }
    });
}

#[test]
fn manager_dispatch_counts_post_handler_space_and_skips_rearm_during_a_stop() {
    with_adapter(|ctx| {
        ctx.access.bind();
        let mut c = context(ctx);
        c.node_ordinal = 2;
        let mut page = PagingBytes([0; 1024]);
        let mut private = [0x11; paging::PRIVATE_SIZE];
        let mut q = build_args(&mut page, &mut private, &mut c, 16);
        q.payload[0] = 0x400000;
        ctx.paging_counts = paging::manager::Counts {
            calls: u32::MAX,
            with_space: u32::MAX,
        };
        for _ in 0..2 {
            ctx.paging_stops = paging::manager::Stops::new(1);
            crate::host::trace_begin();
            let result = build_paging_callback(ctx, &mut q);
            let events = crate::host::trace_end();
            assert_eq!(result as u32, 0xc01e0001);
            assert_eq!(
                events.iter().map(|e| e.0).collect::<std::vec::Vec<_>>(),
                [1, 1, 2, 2]
            );
            assert!(private.iter().all(|b| *b == 0x11));
            assert_eq!(ctx.paging_counts.calls, u32::MAX);
        }
        ctx.paging_stops = paging::manager::Stops::new(0x80000000);
        q.dma_size = 40;
        assert_eq!(build_paging_callback(ctx, &mut q) as u32, 0xc01e0001);
        assert_eq!(
            (ctx.paging_counts.calls, ctx.paging_counts.with_space),
            (0, 0)
        );
        q.operation = 2;
        q.payload[0] = 0;
        q.dma_size = 0;
        assert_eq!(build_paging_callback(ctx, &mut q), 0);
        assert_eq!(
            (ctx.paging_counts.calls, ctx.paging_counts.with_space),
            (1, 0)
        );
        q.operation = 14;
        q.dma_size = 50;
        assert_eq!(build_paging_callback(ctx, &mut q), 0);
        assert_eq!(
            (ctx.paging_counts.calls, ctx.paging_counts.with_space),
            (2, 1)
        );
    });
}

// One observed completion window contains two independently reportable
// records, including a skipped WDDM fence value. The channel is synthetic.
#[test]
fn completed_window_reports_each_record_before_cleanup() {
    with_adapter(|ctx| {
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        let lane = &ctx.lanes[16];
        lane.completed.store(48, Ordering::Release);
        let records = &mut ctx.tracking[16];
        for (sequence, fence) in [(1, 49), (2, 55)] {
            let t = accept_submission(lane, records, sequence, fence, 7, true);
            assert!(records.begin_issue(t, 1, 10));
            assert!(records.end_issue(t, true));
        }
        unsafe { service_deferred_submissions(ctx) };
        assert_eq!(trace.packets, [[1, 49, 2, 0, 0, 0], [1, 55, 2, 0, 0, 0]]);
        assert_eq!(ctx.tracking[16].outstanding(), 0);
        assert_eq!(ctx.lanes[16].completed.load(Ordering::Acquire), 55);
    });
}

unsafe extern "system" fn sync_post_error(
    handle: Handle,
    callback: unsafe extern "system" fn(Pvoid) -> u8,
    data: Pvoid,
    message: u32,
    returned: *mut u8,
) -> NtStatusRaw {
    let old = SpinLock::current_irql();
    crate::host::set_irql(3);
    unsafe { run_at_interrupt(handle, callback, data, message, returned) };
    crate::host::set_irql(old);
    NtStatus::UNSUCCESSFUL.raw()
}

#[test]
fn completed_records_do_not_replay_after_an_error_returned_after_the_callback() {
    with_adapter(|ctx| {
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        ctx.dxgk_interface.dxgk_cb_synchronize_execution = Some(sync_post_error);
        ctx.dxgk_interface.dxgk_cb_queue_dpc = Some(already_queued);
        ctx.dxgk_interface.dxgk_cb_notify_dpc = Some(dpc_notify);
        for id in [49, 55] {
            stage_completion(ctx, 16, id, true);
        }
        ctx.lanes[16].preemption.request(6);
        run_completion(ctx, 16);
        assert_eq!(
            trace.packets,
            [
                [1, 49, 2, 0, 0, 0],
                [1, 55, 2, 0, 0, 0],
                [2, 6, 55, 2, 0, 0]
            ]
        );
        assert_eq!(trace.dpcs, 2);
        assert_eq!(ctx.tracking[16].outstanding(), 0);
        assert_eq!(ctx.lanes[16].preemption.acknowledged(), 6);
        assert!(ctx.dpc.pending());
        run_completion(ctx, 16);
        invoke_dpc(ctx);
        assert_eq!(
            (trace.packets.len(), trace.dpcs, trace.delivered),
            (3, 2, 1)
        );
        assert!(!ctx.dpc.pending());
    });
}

#[test]
fn observed_command_cannot_borrow_another_channels_completion() {
    with_adapter(|ctx| {
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        ctx.hw_exec = unsafe { HwExecManager::alloc_uninit() };
        assert!(!ctx.hw_exec.is_null());
        let mut word = 55u64;
        let t = stage_completion(ctx, 16, 49, false);
        let hw = unsafe { &mut *ctx.hw_exec };
        let ch = &mut hw.channels[0];
        ch.in_use = true;
        ch.ready = true;
        ch.context_handle = 7;
        ch.sem_cpu_va
            .store(from_mut(&mut word) as u64, Ordering::Release);
        ch.submitted_fence.store(55, Ordering::Release);
        ch.notified_fence.store(55, Ordering::Release);
        for (handle, node, engine) in [(2, 2, 0), (1, 1, 0), (1, 2, 1)] {
            let ch = unsafe { &mut (*ctx.hw_exec).channels[0] };
            ch.chan_handle = handle;
            ch.node_ordinal = node;
            ch.engine_ordinal.store(engine, Ordering::Release);
            run_completion(ctx, 16);
            assert!(!ctx.tracking[16].record(t).unwrap().finished);
            assert!(trace.packets.is_empty());
        }
        unsafe {
            (*ctx.hw_exec).channels[0]
                .engine_ordinal
                .store(0, Ordering::Release)
        };
        trace.fail_sync = true;
        run_completion(ctx, 16);
        assert!(ctx.tracking[16].record(t).unwrap().finished);
        ctx.tracking[16].withdraw(7);
        unsafe { ExFreePoolWithTag(ctx.hw_exec.cast(), NVWIN_POOL_TAG) };
        ctx.hw_exec = null_mut();
        trace.fail_sync = false;
        run_completion(ctx, 16);
        assert_eq!(trace.packets, [[1, 49, 2, 0, 0, 0]]);
        assert_eq!(ctx.tracking[16].outstanding(), 0);
    });
}

#[test]
fn completion_window_bounds_sync_work_and_does_not_skip_records() {
    with_adapter(|ctx| {
        let mut trace = InterruptTrace::default();
        set_trace(ctx, &mut trace);
        for id in 1..=65 {
            stage_completion(ctx, 1, id * 3, true);
        }
        for (total, remaining) in [(32, 33), (64, 1), (65, 0)] {
            run_completion(ctx, 1);
            assert_eq!(trace.packets.len(), total);
            assert_eq!(ctx.tracking[1].outstanding(), remaining);
            assert_eq!(ctx.lanes[1].tracked.load(Ordering::Acquire), remaining != 0);
        }
        assert_eq!(trace.dpcs, 3);
        for (i, v) in trace.packets.iter().enumerate() {
            assert_eq!(*v, [1, (i as u32 + 1) * 3, 0, 1, 0, 0]);
        }
    });
}

#[test]
fn local_physical_update_keeps_data_out_of_gp_and_resumes_after_short_copy() {
    with_adapter(|ctx| {
        ctx.access.bind();
        ctx.preemption_caps.update_architecture(0x1b0, 2);
        let mut owner = 0usize;
        let token = from_mut(&mut owner) as usize;
        let pending = ctx
            .wddm_state
            .prepare_process(ArchFamily::Blackwell2, token, 7, 0)
            .unwrap();
        let _ = ctx.wddm_state.finish_process(pending, 7, true);
        let mut c = context(ctx);
        c.node_ordinal = 2;
        c.policy.class = 0;
        c.factory = nv_win_core::wddm_state::context::Factory::Virtual;
        let entries: [DxgkPte; 16] = core::array::from_fn(|i| DxgkPte {
            flags: 65,
            page_address: 0x1234 + i as u64,
        });
        let mut page = PagingBytes([0; 1024]);
        let mut private = [0u8; paging::PRIVATE_SIZE];
        let mut progress = 0;
        for (capacity, n, more, sequence) in
            [(2056, 0, true, 0), (2064, 2, true, 1), (4096, 14, false, 2)]
        {
            page.0.fill(0x5a5a5a5a);
            private.fill(0x55);
            let mut q = build_args(&mut page, &mut private, &mut c, 11);
            q.dma_size = capacity;
            q.multipass_offset = progress;
            let u = unsafe {
                &mut *q
                    .payload
                    .as_mut_ptr()
                    .cast::<DxgkBuildPagingUpdatePageTable>()
            };
            u.update_mode = 2;
            u.h_process = token as Pvoid;
            u.page_table_address_lo = 2;
            u.page_table_address_hi = 0x10000;
            u.start_index = 4;
            u.num_page_table_entries = 16;
            u.p_page_table_entries = entries.as_ptr();
            u.first_pte_virtual_address = 0x8000000;
            let before = q.p_dma_buffer as usize;
            let result = build_paging_callback(ctx, &mut q) as u32;
            assert_eq!(result, if more { 0xc01e_0001 } else { 0 });
            let bytes = if n == 0 { 0 } else { n * 8 + 64 };
            assert_eq!(q.p_dma_buffer as usize - before, bytes as usize);
            assert_eq!(q.dma_size, capacity - bytes);
            assert_eq!(q.multipass_offset, progress + n);
            assert_eq!(private_word(&private, 4), bytes);
            assert_eq!(private_word(&private, 0xf0), u32::from(n > 0));
            assert_eq!(private_word(&private, 0x39c), sequence.max(1));
            assert_eq!(ctx.paging_batches.progress.issued[0], sequence);
            assert_eq!(page.0[bytes as usize / 4], 0x5a5a5a5a);
            if n != 0 {
                let method = (n * 2) as usize;
                for i in 0..n {
                    assert_eq!(
                        page.0[2 * i as usize],
                        ((0x1234 + progress + i) << 12) | 0x601
                    );
                    assert_eq!(page.0[2 * i as usize + 1], 0);
                }
                assert_eq!(
                    &page.0[method..method + 16],
                    &[
                        0x20028098,
                        0,
                        0,
                        0x20068102,
                        0,
                        0x10000 + (4 + progress) * 8,
                        0xfffff000,
                        0xfffff000,
                        n * 8,
                        1,
                        0x20018101,
                        0x400000,
                        0x20018100,
                        0,
                        0x200180c0,
                        0x2186
                    ]
                );
                let id = paging::Identity {
                    context: q.h_system_context as usize,
                    private: q.p_dma_buffer_private_data as usize,
                    base: 0x400000,
                };
                let mut gp = [0; paging::DESCRIPTORS];
                let (count, snapshot) = ctx
                    .paging_batches
                    .take_snapshot(id, bytes, 0, &mut gp)
                    .unwrap();
                assert_eq!((count, snapshot.sequence), (1, sequence));
                assert_eq!(gp[0], (64 << 40) | (0x400000 + u64::from(n * 8)));
            }
            progress = q.multipass_offset;
        }
        assert_eq!(progress, 16);
        let _ = ctx.wddm_state.release_process(token).unwrap();
    });
}

#[test]
fn unsupported_physical_table_owners_and_ranges_never_publish_a_descriptor() {
    with_adapter(|ctx| {
        ctx.access.bind();
        ctx.preemption_caps.update_architecture(0x1b0, 2);
        let mut c = context(ctx);
        let mut page = PagingBytes([0x55555555; 1024]);
        let mut private = [0xa5; paging::PRIVATE_SIZE];
        let entries = [DxgkPte {
            flags: 65,
            page_address: 0x1234,
        }; 2];
        for (level, first, base, owner, expected) in [
            (3, 0, 0, 0, NtStatus::NOT_SUPPORTED),
            (1, 0, 0, 0, NtStatus::NOT_SUPPORTED),
            (0, 0, 0, 1, NtStatus::NOT_SUPPORTED),
            (0, 511, 0, 0, NtStatus::INVALID_PARAMETER),
            (0, 0, u64::MAX - 7, 0, NtStatus::INVALID_PARAMETER),
        ] {
            let mut q = build_args(&mut page, &mut private, &mut c, 11);
            let u = unsafe {
                &mut *q
                    .payload
                    .as_mut_ptr()
                    .cast::<DxgkBuildPagingUpdatePageTable>()
            };
            u.update_mode = 2;
            u.page_table_level = level;
            u.page_table_address_lo = 2;
            u.page_table_address_hi = base;
            u.start_index = first;
            u.h_allocation = owner as Pvoid;
            u.num_page_table_entries = 2;
            u.p_page_table_entries = entries.as_ptr();
            assert_eq!(build_paging_callback(ctx, &mut q), expected.raw());
            assert_eq!(q.multipass_offset, 0);
            assert_eq!(q.dma_size, 4096);
            assert_eq!(private, [0xa5; paging::PRIVATE_SIZE]);
            assert_eq!(page.0, [0x55555555; 1024]);
        }
    });
}

// Synthetic external bindings. The paging channel is on a separate
// device. Its own PDB and tracking header must never become the target.
fn paging_owners(ctx: &mut WddmAdapterContext, token: usize) -> (WddmContextWrapper, u32) {
    use nv_win_core::wddm_state::directory::Installed;
    let system = Installed::coherent(0x40000, 3, 0x280000, 0x280806, 0x8755400000).unwrap();
    paging_owners_with_system(ctx, token, 0x40000, system)
}

fn paging_owners_with_system(
    ctx: &mut WddmAdapterContext,
    token: usize,
    root: u64,
    system: nv_win_core::wddm_state::directory::Installed,
) -> (WddmContextWrapper, u32) {
    use nv_win_core::wddm_state::directory::Installed;
    ctx.access.bind();
    ctx.preemption_caps.update_architecture(0x1b0, 2);
    let mut c = context(ctx);
    let state = &mut ctx.wddm_state;
    let p = state
        .prepare_process(ArchFamily::Blackwell2, token, 7, 0)
        .unwrap();
    let _ = state.finish_process(p, 7, true);
    let owner = state.process_owner(token).unwrap();
    let device = state.create_device_for_process(0, owner).unwrap();
    let target = state.create_context(device, 0, 1).unwrap();
    state
        .publish_context_root(target, 0x20000, 0x30004)
        .unwrap();
    let paging_device = state.create_device(0).unwrap();
    let sys = state
        .create_context(paging_device, nv_win_core::wddm_state::PAGING_NODE, 1)
        .unwrap();
    state.publish_context_root(sys, root, 0x50004).unwrap();
    assert!(state.publish_system_context(sys));
    assert!(state.publish_installed(sys, system));
    assert!(state.publish_installed(
        target,
        Installed::coherent(0x20000, 17, 0x1234567000, 0x1234567806, 0x510000).unwrap()
    ));
    c.handle = sys;
    c.device = paging_device as usize;
    c.node_ordinal = nv_win_core::wddm_state::PAGING_NODE;
    c.policy.class = 0;
    (c, target)
}

// Continue the GSP fixture through the actual BuildPagingBuffer callback.
// This passes only the copyable readback across the large-stack boundary.
impl HwExecManager {
    pub(crate) fn check_copy_flush(&self, index: usize) {
        let channel = &self.channels[index];
        let system = self.installed_directory(index).unwrap();
        let slot = channel.vaspace_idx;
        let root = self.vaspaces[slot].root_pd2_pa;
        let target = channel.fence_pb_va + 0x60;
        with_adapter(move |ctx| {
            let mut owner = 0usize;
            let token = from_mut(&mut owner) as usize;
            let (mut c, _) = paging_owners_with_system(ctx, token, root, system);
            let mut page = PagingBytes([0xcccccccc; 1024]);
            let mut private = [0xa5; paging::PRIVATE_SIZE];
            let mut q = build_args(&mut page, &mut private, &mut c, 12);
            q.payload[2] = token as u64;
            let (hi, lo) = ((target >> 32) as u32, target as u32);
            for next in 0..2 {
                q.p_dma_buffer = page.0.as_mut_ptr().cast();
                q.dma_size = 164;
                assert_eq!(build_paging_callback(ctx, &mut q), 0);
                assert_eq!(page.0[1..4], [hi, lo, next]);
                assert_eq!(page.0[7..10], [lo, hi, next]);
                assert_eq!(page.0[13..17], [0, 0, 0x34567aa0, 0x48000012]);
                assert_eq!(ctx.paging_batches.directories(), (1 << 17) | (1 << slot));
                assert!(ctx.wddm_state.publish_installed(c.handle, system));
            }
            ctx.paging_batches
                .discard_context(q.h_system_context as usize);
            assert_eq!(ctx.paging_batches.directories(), 0);
            ctx.wddm_state.release_process(token).unwrap();
        });
    }
}

#[test]
fn process_flush_orders_the_table_copy_and_fill_through_virtual_submission() {
    use nv_win_core::wddm_state::context::Factory;
    for factory in [Factory::Ordinary, Factory::Virtual] {
        for physical in [false, true] {
            with_adapter(move |ctx| {
                let mut token_object = 0usize;
                let token = from_mut(&mut token_object) as usize;
                let (mut c, target) = paging_owners(ctx, token);
                c.factory = factory;
                let mut dma = PagingBytes([0x5a5a5a5a; 1024]);
                let mut private = [0xa5; paging::PRIVATE_SIZE];
                let mut ap = private_allocation([2; 3]);
                ap[0x6e] = 1;
                let h = registered_surface(ctx, &mut ap);
                let mut pt = [0u64; 512];
                let source = [DxgkPte {
                    flags: 65,
                    page_address: 0x1234,
                }; 16];
                let copy = if physical { 192 } else { 0 };
                let mut offset = 0;
                for (op, bytes, progress) in [(11, copy, 16), (12, 88, 0), (9, 84, 2)] {
                    let mut q = build_args(&mut dma, &mut private, &mut c, op);
                    q.p_dma_buffer = unsafe { dma.0.as_mut_ptr().cast::<u8>().add(offset).cast() };
                    q.dma_buffer_write_offset = offset as u32;
                    q.dma_size = 4096 - q.dma_buffer_write_offset;
                    let capacity = q.dma_size;
                    if op == 11 {
                        let u = unsafe {
                            &mut *q
                                .payload
                                .as_mut_ptr()
                                .cast::<DxgkBuildPagingUpdatePageTable>()
                        };
                        u.page_table_address_lo = if physical { 2 } else { pt.as_mut_ptr() as u64 };
                        u.page_table_address_hi = 0x10000;
                        u.update_mode = if physical { 2 } else { 0 };
                        u.h_process = token as Pvoid;
                        u.num_page_table_entries = 16;
                        u.first_pte_virtual_address = 0x100400000;
                        u.p_page_table_entries = source.as_ptr();
                    } else if op == 12 {
                        q.payload[1] = 0x20000; // Windows PD2
                        q.payload[2] = token as u64;
                        q.payload[3] = 0x100400000;
                        q.payload[4] = 0x100410000;
                    } else {
                        q.payload[0] = h as u64;
                        q.payload[2] = 4096;
                        q.payload[4] = 0x100400000;
                    }
                    let old = q.p_dma_buffer as usize;
                    assert_eq!(build_paging_callback(ctx, &mut q), 0);
                    assert_eq!(q.p_dma_buffer as usize - old, bytes);
                    assert_eq!(q.multipass_offset, progress);
                    assert_eq!(
                        q.dma_size,
                        capacity
                            - if factory == Factory::Virtual {
                                bytes as u32
                            } else {
                                0
                            }
                    );
                    offset += bytes;
                }
                let start = copy / 4;
                // 141995CC0, 140E1F120 and 141996E70. Independent
                // constructor token zero, fourth row, aperture two.
                assert_eq!(
                    dma.0[start..start + 22],
                    [
                        0x20038090, 0x87, 0x55400060, 0, 0x200180c0, 0xc, 0x20058017, 0x55400060,
                        0x87, 0, 0, 0, 0x2004800a, 0x400004, 1, 0x34567aa0, 0x48000012, 0x2004800a,
                        0, 0, 0, 0x80000000
                    ]
                );
                assert_eq!(dma.0[start + 22], 0x20048100);
                assert_eq!(dma.0[offset / 4], 0x5a5a5a5a);
                let mask = (1 << 17) | (1 << 3);
                assert_eq!(ctx.paging_batches.directories(), mask);
                ctx.wddm_state.withdraw_context_root(target);
                // No new request can select this target. The existing
                // one must survive through both partial submissions.
                assert!(ctx
                    .wddm_state
                    .channel_flush(c.handle, token, 0, 0)
                    .is_none());
                ctx.hw_exec = unsafe { HwExecManager::alloc_uninit() };
                assert!(!ctx.hw_exec.is_null());
                let mut s: DxgkArgSubmitCommandVirtual = unsafe { core::mem::zeroed() };
                s.h_context = from_mut(&mut c).cast();
                s.dma_buffer_private_data = private.as_mut_ptr().cast();
                s.flags = 1;
                s.node_ordinal = c.node_ordinal;
                s.submission_fence_id = 49;
                s.dma_buffer_virtual_address = 0x400000;
                s.dma_buffer_size = copy as u32 + 88;
                assert_eq!(
                    unsafe { dxgk_ddi_submit_command_virtual(from_mut(ctx).cast(), &s) },
                    0
                );
                assert_eq!(ctx.paging_batches.directories(), mask);
                let n = usize::from(physical);
                assert_eq!(ctx.d3d_q[0].pre_n as usize, n + 1);
                if physical {
                    assert_eq!(ctx.d3d_q[0].pre_gp[0], 0x400000400080);
                }
                assert_eq!(ctx.d3d_q[0].pre_gp[n], 0x580000400000 + copy as u64);
                s.dma_buffer_virtual_address += u64::from(s.dma_buffer_size);
                s.dma_buffer_size = 84;
                s.submission_fence_id = 50;
                assert_eq!(
                    unsafe { dxgk_ddi_submit_command_virtual(from_mut(ctx).cast(), &s) },
                    0
                );
                assert_eq!(ctx.d3d_q[1].pre_n, 1);
                assert_eq!(ctx.d3d_q[1].pre_gp[0], 0x540000400058 + copy as u64);
                assert_eq!(ctx.paging_batches.directories(), 0);
                assert_eq!(
                    retained_directories(&ctx.paging_batches, &ctx.tracking),
                    mask
                );
                let lane = gp_lane(c.node_ordinal, 0).unwrap();
                assert_eq!(ctx.tracking[lane].directories(), mask);
                assert_eq!(ctx.tracking[lane].outstanding(), 2);
                // No hardware in the fixture. Abandon the unissued queue.
                ctx.tracking[lane].discard();
                assert_eq!(retained_directories(&ctx.paging_batches, &ctx.tracking), 0);
                assert_eq!(ctx.lanes[lane].completed.load(Ordering::Acquire), 0);
                unsafe {
                    release_allocation_record(ctx, h);
                    ExFreePoolWithTag(ctx.hw_exec.cast(), NVWIN_POOL_TAG)
                };
                ctx.hw_exec = null_mut();
            });
        }
    }
}

#[test]
fn flush_only_spends_a_token_after_admission_and_keeps_it_on_rebind() {
    use nv_win_core::wddm_state::directory::Installed;
    with_adapter(|ctx| {
        let mut owner = 0usize;
        let token = from_mut(&mut owner) as usize;
        let (mut c, _) = paging_owners(ctx, token);
        let mut page = PagingBytes([0xcccccccc; 1024]);
        let mut private = [0xa5; paging::PRIVATE_SIZE];
        let mut q = build_args(&mut page, &mut private, &mut c, 12);
        // REA 1032 (141996e8c..ef8): missing target PDB falls back to global
        // invalidate ([0, 0, 0x2a1, 0x48000000]) instead of INVALID_PARAMETER,
        // while insufficient DMA (< 164 B) still returns 0xC01E0001 without
        // spending a tracking token.
        q.payload[2] = token as u64;
        q.dma_size = 160;
        assert_eq!(build_paging_callback(ctx, &mut q), 0xc01e0001u32 as i32);
        assert_eq!(private_word(&private, 0xf0), 0);
        assert_eq!(ctx.paging_batches.directories(), 0);
        assert_eq!(page.0[0], 0xcccccccc);
        q.dma_size = 164;
        for next in 0..2 {
            q.p_dma_buffer = page.0.as_mut_ptr().cast();
            assert_eq!(build_paging_callback(ctx, &mut q), 0);
            assert_eq!(page.0[3], next);
            assert_eq!(page.0[9], next);
            // Both range endpoints zero. This is a process flush.
            assert_eq!(page.0[13..17], [0, 0, 0x34567aa0, 0x48000012]);
            assert!(ctx.wddm_state.publish_installed(
                c.handle,
                Installed::coherent(0x40000, 3, 0x280000, 0x280806, 0x8755400000).unwrap()
            ));
        }
        assert_ne!(ctx.paging_batches.directories(), 0);
        ctx.paging_batches
            .discard_context(q.h_system_context as usize);
        assert_eq!(ctx.paging_batches.directories(), 0);
        ctx.wddm_state.release_process(token).unwrap();
        q.p_dma_buffer = page.0.as_mut_ptr().cast();
        assert_eq!(build_paging_callback(ctx, &mut q), 0);
        // Released process has no PDB -> global invalidate referencing only the paging slot (3).
        assert_eq!(page.0[13..17], [0, 0, 0x0000_02a1, 0x4800_0000]);
        assert_eq!(ctx.paging_batches.directories(), 1 << 3);
    });
}

#[test]
fn installed_directory_requires_coherent_readback_and_successful_release() {
    use crate::dma::{DmaAllocation, DEFAULT_DMA_MAX_PHYS};
    use nv_win_core::mmu::Aperture;
    use nv_win_core::wddm_state::directory::Installed;
    let baseline = crate::host::pool_balance();
    let ptr = unsafe { HwExecManager::alloc_uninit() };
    assert!(!ptr.is_null());
    let hw = unsafe { &mut *ptr };
    let mut bar = MappedBar0::unmapped();
    let slot = 63;
    let page = || unsafe { DmaAllocation::alloc_coherent(4096, DEFAULT_DMA_MAX_PHYS) }.unwrap();
    let pd4 = page();
    let pa = pd4.phys_addr();
    let pd2 = pa + 0x2000;
    let tracking = crate::hw_exec::KMD_VA_BASE;
    let va = &mut hw.vaspaces[slot];
    va.in_use = true;
    va.pd_bound = true;
    va.root_ap = Aperture::SystemCoherent;
    va.root_pd2_pa = pd2;
    va.record_directory(123, 234, 5);
    va.pd4_dma = Some(pd4);
    let channel = &mut hw.channels[0];
    channel.in_use = true;
    channel.ready = true;
    channel.vaspace_idx = slot;
    channel.work_submit_token = 17;
    channel.fence_pb_va = tracking;
    channel.fence_pb_dma = Some(page());
    channel.instance_dma = Some(page());
    let ramin = unsafe {
        channel
            .instance_dma
            .as_mut()
            .unwrap()
            .as_mut_ptr()
            .add(0x200)
            .cast::<u64>()
    };
    hw.test_ordinary(0, 123, 234);
    for wrong in [0, pa, pa | 0x805, pa | 0x807, pd2 | 0x806] {
        unsafe { core::ptr::write_volatile(ramin, wrong) };
        assert_eq!(hw.installed_directory(0), None);
    }
    unsafe { core::ptr::write_volatile(ramin, pa | 0x806) };
    let expected = Installed::coherent(pd2, slot, pa, pa | 0x806, tracking).unwrap();
    assert_eq!(hw.installed_directory(0), Some(expected));
    hw.channels[0].ready = false;
    assert_eq!(hw.installed_directory(0), None);
    hw.reclaim_directory(slot, 0, None, &mut bar);
    assert_eq!(hw.vaspaces[slot].root_pd2_pa, pd2);
    hw.channels[0].in_use = false;
    hw.channels[0].fence_pb_dma.take();
    hw.channels[0].instance_dma.take();
    // With no RM service the old key must be detached, but owned storage
    // cannot be freed until the handle and queued references are gone.
    hw.reclaim_directory(slot, 0, None, &mut bar);
    assert_eq!(hw.vaspaces[slot].root_pd2_pa, 0);
    assert_eq!(hw.vaspaces[slot].gsp_vaspace_handle, 5);
    assert!(hw.vaspaces[slot].pd4_dma.is_some());
    hw.vaspaces[slot].gsp_vaspace_handle = 0;
    hw.reclaim_directory(slot, 1 << slot, None, &mut bar);
    assert!(hw.vaspaces[slot].in_use && hw.vaspaces[slot].pd4_dma.is_some());
    hw.reclaim_directory(slot, 0, None, &mut bar);
    assert!(!hw.vaspaces[slot].in_use && hw.vaspaces[slot].pd4_dma.is_none());
    unsafe { ExFreePoolWithTag(ptr.cast(), NVWIN_POOL_TAG) };
    assert_eq!(crate::host::pool_balance(), baseline);
}

#[path = "primary.rs"]
mod primary;

#[path = "startup.rs"]
mod startup;

// 14187E97C..E9AC diagnoses an absent context without dispatching it.
#[test]
fn destroy_context_without_a_handle_is_a_noop() {
    let before = crate::host::pool_balance();
    assert_eq!(unsafe { dxgk_ddi_destroy_context(null_mut()) }, 0);
    assert_eq!(crate::host::pool_balance(), before);
}

#[test]
fn calibration_uses_the_inclusive_bound_and_preserves_flags() {
    use nv_win_abi::wddm::PciResourceBar;
    use nv_win_core::{gpu::MmioAccess, wddm_state::SCHEDULER_NODES};
    with_adapter(|ctx| {
        let sample = |ctx: &mut WddmAdapterContext, node: u32, tick: u64, gpu: u64, hz: u64| {
            crate::host::set_ticks(tick as i64);
            let mut data = [0xa5u8; 40];
            let st = unsafe {
                dxgk_ddi_calibrate_gpu_clock(
                    from_mut(ctx).cast(),
                    node,
                    0,
                    data.as_mut_ptr().cast(),
                )
            };
            assert_eq!(st, NtStatus::SUCCESS.raw());
            assert_eq!(&data[24..], &[0xa5; 16]);
            assert_eq!(&data[..8], &hz.to_le_bytes());
            assert_eq!(&data[8..16], &gpu.to_le_bytes());
            assert_eq!(&data[16..24], &tick.to_le_bytes());
            assert_eq!(unsafe { crate::nt::KeGetCurrentIrql() }, 2);
        };
        let hz = 1_000_000_000;
        let bar = PciResourceBar {
            physical_address: 0x10000,
            size: 0x10000,
            ..Default::default()
        };
        ctx.bar0_map = unsafe { MappedBar0::map(bar) }.unwrap();
        ctx.bar0_map.write32(0x9410, 1);
        ctx.bar0_map.write32(0x9400, 7);
        crate::host::set_irql(2);
        sample(ctx, SCHEDULER_NODES, 101, 0x100000007, hz);
        ctx.bar0_map.write32(0x9400, 8);
        sample(ctx, SCHEDULER_NODES + 1, 102, 0x100000007, hz);
        ctx.emulator = true;
        let mut data = [0xa5u8; 32];
        assert_eq!(
            unsafe {
                dxgk_ddi_calibrate_gpu_clock(from_mut(ctx).cast(), 0, 0, data.as_mut_ptr().cast())
            },
            NtStatus::INVALID_PARAMETER.raw()
        );
        assert_eq!(data, [0xa5; 32]);
        ctx.emulator_clock = true;
        sample(ctx, 0, 103, 0x100000008, hz);
        crate::host::set_irql(0);
        unsafe { ctx.bar0_map.unmap() };
        crate::host::set_irql(2);
        sample(ctx, 0, 104, 0x100000008, hz);
        crate::host::set_irql(0);
    });
}

#[test]
fn flush_tlb_falls_back_to_global_invalidate_and_handles_unbound_system_root() {
    with_adapter(|ctx| {
        let mut owner = 0usize;
        let token = from_mut(&mut owner) as usize;
        let (mut c, _) = paging_owners(ctx, token);
        let mut page = PagingBytes([0xcccccccc; 1024]);
        let mut private = [0xa5; paging::PRIVATE_SIZE];

        // 1. Unbound target process (token = 0 or unknown) falls back to 621.01
        //    global invalidate ([0, 0, 0x2a1, 0x4800_0000]) per REA 1032.
        let mut q = build_args(&mut page, &mut private, &mut c, 12);
        q.payload[2] = 0;
        q.dma_size = 164;
        assert_eq!(build_paging_callback(ctx, &mut q), 0);
        assert_eq!(page.0[13..17], [0, 0, 0x0000_02a1, 0x4800_0000]);

        // 2. When the system paging context itself has no installed directory yet,
        //    FlushTlb returns STATUS_SUCCESS (0 bytes) instead of INVALID_PARAMETER
        //    so dxgmms2!VIDMM_GLOBAL::FlushGpuVaTlb does not BugCheck 0x10E (0xB).
        ctx.wddm_state.withdraw_context_root(c.handle);
        let mut page2 = PagingBytes([0xdddddddd; 1024]);
        let mut private2 = [0x5a; paging::PRIVATE_SIZE];
        let mut q2 = build_args(&mut page2, &mut private2, &mut c, 12);
        q2.payload[2] = token as u64;
        q2.dma_size = 164;
        let before = q2.p_dma_buffer;
        assert_eq!(build_paging_callback(ctx, &mut q2), 0);
        assert_eq!(q2.p_dma_buffer, before);
        assert_eq!(page2.0[0], 0xdddddddd);
    });
}
