#![cfg(feature = "debug-render-3d")]

use bevy::{
    pbr::{MeshPipeline, MeshUniform},
    render::{
        batching::{gpu_preprocessing::UntypedPhaseBatchedInstanceBuffers, GetBatchData},
        render_resource::{
            binding_types::storage_buffer, BindGroupEntry, BindingType, ShaderStages,
        },
        renderer::RenderDevice,
    },
};

#[test]
fn pbr_instance_allocation_matches_the_shader_array_stride() {
    let (device, _queue) = wgpu::Device::noop(&wgpu::DeviceDescriptor::default());
    let device = RenderDevice::from(device);
    let mut phase =
        UntypedPhaseBatchedInstanceBuffers::<<MeshPipeline as GetBatchData>::BufferData>::new();
    // Binding 6 is the writable mesh instance array in Bevy's GPU preprocessing pass.
    let output = storage_buffer::<MeshUniform>(false).build(6, ShaderStages::COMPUTE);
    let BindingType::Buffer {
        min_binding_size: Some(stride),
        ..
    } = output.ty
    else {
        panic!("mesh preprocessing output has no minimum binding size");
    };
    let layout = device.create_bind_group_layout("mesh preprocessing output", &[output]);

    for count in [1, 3] {
        phase.data_buffer.clear();
        phase.data_buffer.add_multiple(count);
        phase.data_buffer.write_buffer(&device);
        let actual_bytes = phase.data_buffer.buffer().unwrap().size();
        assert_eq!(
            actual_bytes,
            count as u64 * stride.get(),
            "{count} mesh instances"
        );
        device.create_bind_group(
            "mesh preprocessing output",
            &layout,
            &[BindGroupEntry {
                binding: 6,
                resource: phase.instance_data_binding().unwrap(),
            }],
        );
    }
}
