hw_display_modules = {}

system_ss.add(when: 'CONFIG_DDC', if_true: files('i2c-ddc.c'))
system_ss.add(when: 'CONFIG_EDID', if_true: files('edid-generate.c', 'edid-region.c'))

system_ss.add(when: 'CONFIG_FW_CFG_DMA', if_true: files('ramfb.c'))
stub_ss.add(files('ramfb-stubs.c'))
system_ss.add(when: 'CONFIG_FW_CFG_DMA', if_true: files('ramfb-standalone.c'))

system_ss.add(when: 'CONFIG_VGA_CIRRUS', if_true: files('cirrus_vga.c'))
system_ss.add(when: ['CONFIG_VGA_CIRRUS', 'CONFIG_VGA_ISA'], if_true: files('cirrus_vga_isa.c'))
system_ss.add(when: 'CONFIG_G364FB', if_true: files('g364fb.c'))
system_ss.add(when: 'CONFIG_JAZZ_LED', if_true: files('jazz_led.c'))
system_ss.add(when: 'CONFIG_PL110', if_true: files('pl110.c'))
system_ss.add(when: 'CONFIG_IMX6UL_LCDIF', if_true: files('imx6ul_lcdif.c'))
system_ss.add(when: 'CONFIG_SII9022', if_true: files('sii9022.c'))
system_ss.add(when: 'CONFIG_SSD0303', if_true: files('ssd0303.c'))
system_ss.add(when: 'CONFIG_SSD0323', if_true: files('ssd0323.c'))
system_ss.add(when: 'CONFIG_XEN_BUS', if_true: files('xenfb.c'))

system_ss.add(when: 'CONFIG_VGA_PCI', if_true: files('vga-pci.c'))
system_ss.add(when: 'CONFIG_VGA_ISA', if_true: files('vga-isa.c'))
system_ss.add(when: 'CONFIG_VGA_MMIO', if_true: files('vga-mmio.c'))
system_ss.add(when: 'CONFIG_VMWARE_VGA', if_true: files('vmware_vga.c'))
if host_os == 'darwin'
  # PassthroughOpenGL (VirtualIntelMac): Mach audit trailers on the VRAM/RAM service.
  system_ss.add(when: 'CONFIG_VMWARE_VGA', if_true: declare_dependency(link_args: ['-lbsm']))
  # VirtualIntelMac's Mojave OpenGL command transport (PCI 1b36:10f0, no display)
  system_ss.add(when: 'CONFIG_VMWARE_VGA', if_true: files('vim-gl-headless.c'))
  # vmware-svga hands the PassthroughOpenGL executor's IOSurface frames to the
  # console as Metal scanout textures; vmware_vga.c tests CONFIG_VMSVGA_GPU_DISPLAY
  if metal.found() and iosurface.found()
    system_ss.add(when: 'CONFIG_VMWARE_VGA', if_true: [
      files('vmware_vga_gpu.c', 'vmware_vga_metal.m'), metal, iosurface])
  endif
endif
system_ss.add(when: 'CONFIG_BOCHS_DISPLAY', if_true: files('bochs-display.c'))

system_ss.add(when: 'CONFIG_EXYNOS4', if_true: files('exynos4210_fimd.c'))
system_ss.add(when: 'CONFIG_FRAMEBUFFER', if_true: files('framebuffer.c'))

system_ss.add(when: 'CONFIG_RASPI', if_true: files('bcm2835_fb.c'))
system_ss.add(when: 'CONFIG_SM501', if_true: files('sm501.c'))
system_ss.add(when: 'CONFIG_TCX', if_true: files('tcx.c'))
system_ss.add(when: 'CONFIG_CG3', if_true: files('cg3.c'))
system_ss.add(when: 'CONFIG_MACFB', if_true: files('macfb.c'))
system_ss.add(when: 'CONFIG_NEXTCUBE', if_true: files('next-fb.c'))

system_ss.add(when: 'CONFIG_VGA', if_true: files('vga.c'))
system_ss.add(when: 'CONFIG_VIRTIO', if_true: files('virtio-dmabuf.c'))
system_ss.add(when: 'CONFIG_DM163', if_true: files('dm163.c'))
system_ss.add(when: 'CONFIG_VHOST_USER_MEDIA', if_true: files('vhost-user-media.c'))
system_ss.add(when: ['CONFIG_VHOST_USER_MEDIA', 'CONFIG_VIRTIO_PCI'],
  if_true: files('vhost-user-media-pci.c'))

stub_ss.add([files('acpi-vga-stub.c'), pixman])
if (config_all_devices.has_key('CONFIG_VGA_CIRRUS') or
    config_all_devices.has_key('CONFIG_VGA_PCI') or
    config_all_devices.has_key('CONFIG_VMWARE_VGA') or
    config_all_devices.has_key('CONFIG_ATI_VGA')
   )
  system_ss.add(when: 'CONFIG_ACPI', if_true: files('acpi-vga.c'))
endif

if config_all_devices.has_key('CONFIG_QXL')
  qxl_ss = ss.source_set()
  qxl_ss.add(when: 'CONFIG_QXL', if_true: [files('qxl.c', 'qxl-logger.c', 'qxl-render.c'),
                                           pixman, spice])
  qxl_ss.add(when: 'CONFIG_ACPI', if_true: files('acpi-vga.c'))
  hw_display_modules += {'qxl': qxl_ss}
endif

# The R300 fragment programs are generated as GLSL and compiled at run time
# with shaderc (GLSL -> SPIR-V); SPIRV-Cross turns SPIR-V into MSL for the
# Metal backend.  Homebrew ships SPIRV-Cross's C API only as static
# libraries, which need its other parts and the C++ runtime.
r300_shader_deps = []
if config_all_devices.has_key('CONFIG_PPC_MAC_GPU')
  # UTM's sysroot has only the static shaderc_combined (C++, so libc++)
  shaderc = dependency('shaderc_combined', required: false, method: 'pkg-config')
  if host_os == 'darwin' and shaderc.found()
    shaderc = declare_dependency(dependencies: shaderc, link_args: ['-lc++'])
  else
    shaderc = dependency('shaderc', required: true, method: 'pkg-config')
  endif
  spirv_cross = dependency('spirv-cross-c-shared', required: false, method: 'pkg-config')
  if spirv_cross.found()
    r300_shader_deps = [shaderc, spirv_cross]
  else
    spirv_cross = dependency('spirv-cross-c', required: true, method: 'pkg-config')
    spvc_libdir = spirv_cross.get_variable(pkgconfig: 'libdir')
    spvc_libs = [spirv_cross]
    foreach l : ['msl', 'hlsl', 'cpp', 'reflect', 'glsl', 'util', 'core']
      spvc_libs += cc.find_library('spirv-cross-' + l, dirs: [spvc_libdir], required: true)
    endforeach
    spvc_libs += declare_dependency(link_args: host_os == 'darwin' ? ['-lc++'] : ['-lstdc++'])
    r300_shader_deps = [shaderc] + spvc_libs
  endif
endif

system_ss.add(when: 'CONFIG_PPC_MAC_GPU', if_true: [files(
  'ppc_mac_gpu.c',
  'r300/r300_state.c',
  'r300/r300_pvs.c',
  'r300/r300_us.c',
  'r300/r300_spirv.c',
  'r300/r300_draw.c',
  'ppc_mac_gpu_renderer_sw.c',
  'ppc_mac_gpu_vp.c',
), pixman] + r300_shader_deps)

# Vulkan backend for the R300 (renderer=vulkan): MoltenVK through the
# Vulkan loader on macOS, the loader alone elsewhere.  Optional: without
# it the device refuses renderer=vulkan.
if config_all_devices.has_key('CONFIG_PPC_MAC_GPU')
  ppc_vulkan = dependency('vulkan', required: false, method: 'pkg-config')
  if ppc_vulkan.found() and cc.has_header('vulkan/vulkan.h', dependencies: ppc_vulkan)
    system_ss.add(when: 'CONFIG_PPC_MAC_GPU', if_true: [
      files('ppc_mac_gpu_vulkan.c'), ppc_vulkan,
      declare_dependency(compile_args: ['-DCONFIG_PPC_MAC_GPU_VULKAN'])])
  endif
endif

if host_os == 'darwin'
  metal_fw = dependency('appleframeworks', modules: ['Foundation', 'Metal', 'QuartzCore'], required: false)
  if metal_fw.found()
    system_ss.add(when: 'CONFIG_PPC_MAC_GPU', if_true: [files('ppc_mac_gpu_metal.m'), metal_fw])
  endif
endif

system_ss.add(when: 'CONFIG_DPCD', if_true: files('dpcd.c'))
system_ss.add(when: 'CONFIG_XLNX_DISPLAYPORT', if_true: files('xlnx_dp.c'))

system_ss.add(when: 'CONFIG_ARTIST', if_true: files('artist.c'))

system_ss.add(when: 'CONFIG_ATI_VGA', if_true: [files('ati.c', 'ati_2d.c', 'ati_dbg.c'), pixman])

# VirtualIntelMac's in-process bridge for Intel guests (4 KiB pages on a 16 KiB host)
pvg_common = files('apple-gfx.m')
if host_os == 'darwin' and host_arch == 'aarch64' and pvg.found()
  apple_gfx_arm64_bridge_lib = static_library(
    'apple_gfx_arm64_bridge',
    files('apple-gfx-arm64-bridge.mm'),
    implicit_include_directories: false,
    include_directories: include_directories('.'),
    objcpp_args: ['-Wno-deprecated-declarations'],
    dependencies: [pvg],
  )
  pvg_common += files('apple-gfx-legacy-shadow.m', 'apple-gfx-host-air-repair.m')
  pvg_bridge = declare_dependency(link_with: apple_gfx_arm64_bridge_lib, link_args: ['-lc++'])
else
  pvg_bridge = []
endif
system_ss.add(when: [pvg, 'CONFIG_MAC_PVG_PCI'],     if_true: [pvg_common, files('apple-gfx-pci.m'), pvg_bridge])
system_ss.add(when: [pvg, 'CONFIG_MAC_PVG_MMIO'],    if_true: [pvg_common, files('apple-gfx-mmio.m'), pvg_bridge])

if config_all_devices.has_key('CONFIG_VIRTIO_GPU')
  virtio_gpu_ss = ss.source_set()
  virtio_gpu_ss.add(when: 'CONFIG_VIRTIO_GPU',
                    if_true: [files('virtio-gpu-base.c', 'virtio-gpu.c'), pixman])
  if host_os == 'linux'
    virtio_gpu_ss.add(files('virtio-gpu-udmabuf.c'))
  else
    virtio_gpu_ss.add(files('virtio-gpu-udmabuf-stubs.c'))
  endif
  virtio_gpu_ss.add(when: 'CONFIG_VHOST_USER_GPU', if_true: files('vhost-user-gpu.c'))
  hw_display_modules += {'virtio-gpu': virtio_gpu_ss}

  if virgl.found() and opengl.found()
    virtio_gpu_gl_ss = ss.source_set()
    virtio_gpu_gl_ss.add(when: ['CONFIG_VIRTIO_GPU', virgl, opengl],
                         if_true: [files('virtio-gpu-gl.c', 'virtio-gpu-virgl.c'), pixman, virgl])
    hw_display_modules += {'virtio-gpu-gl': virtio_gpu_gl_ss}
  endif

  if rutabaga.found()
    virtio_gpu_rutabaga_ss = ss.source_set()
    virtio_gpu_rutabaga_ss.add(when: ['CONFIG_VIRTIO_GPU', rutabaga],
                               if_true: [files('virtio-gpu-rutabaga.c'), pixman])
    hw_display_modules += {'virtio-gpu-rutabaga': virtio_gpu_rutabaga_ss}
  endif
endif

if config_all_devices.has_key('CONFIG_FW_CFG_DMA')
  virtio_ramfb_ss = ss.source_set()
  virtio_ramfb_ss.add(when: 'CONFIG_FW_CFG_DMA', if_true: files('virtio-ramfb.c'))
  hw_display_modules += {'virtio-ramfb': virtio_ramfb_ss}
  virtio_ramfb_gl_ss = ss.source_set()
  virtio_ramfb_gl_ss.add(when: ['CONFIG_FW_CFG_DMA', virgl, opengl],
                       if_true: files('virtio-ramfb-gl.c'))
  hw_display_modules += {'virtio-ramfb-gl': virtio_ramfb_gl_ss}
endif

if config_all_devices.has_key('CONFIG_VIRTIO_PCI')
  virtio_gpu_pci_ss = ss.source_set()
  virtio_gpu_pci_ss.add(when: ['CONFIG_VIRTIO_GPU', 'CONFIG_VIRTIO_PCI'],
                        if_true: [files('virtio-gpu-pci.c'), pixman])
  virtio_gpu_pci_ss.add(when: ['CONFIG_VHOST_USER_GPU', 'CONFIG_VIRTIO_PCI'],
                        if_true: files('vhost-user-gpu-pci.c'))
  hw_display_modules += {'virtio-gpu-pci': virtio_gpu_pci_ss}

  if virgl.found() and opengl.found()
    virtio_gpu_pci_gl_ss = ss.source_set()
    virtio_gpu_pci_gl_ss.add(when: ['CONFIG_VIRTIO_GPU', 'CONFIG_VIRTIO_PCI', virgl, opengl],
                             if_true: [files('virtio-gpu-pci-gl.c'), pixman])
    hw_display_modules += {'virtio-gpu-pci-gl': virtio_gpu_pci_gl_ss}
  endif
  if rutabaga.found()
    virtio_gpu_pci_rutabaga_ss = ss.source_set()
    virtio_gpu_pci_rutabaga_ss.add(when: ['CONFIG_VIRTIO_GPU', 'CONFIG_VIRTIO_PCI', rutabaga],
                                   if_true: [files('virtio-gpu-pci-rutabaga.c'), pixman])
    hw_display_modules += {'virtio-gpu-pci-rutabaga': virtio_gpu_pci_rutabaga_ss}
  endif
endif

if config_all_devices.has_key('CONFIG_VIRTIO_VGA')
  virtio_vga_ss = ss.source_set()
  virtio_vga_ss.add(when: 'CONFIG_VIRTIO_VGA',
                    if_true: [files('virtio-vga.c'), pixman])
  virtio_vga_ss.add(when: 'CONFIG_VHOST_USER_VGA',
                    if_true: files('vhost-user-vga.c'))
  virtio_vga_ss.add(when: 'CONFIG_ACPI', if_true: files('acpi-vga.c'))
  hw_display_modules += {'virtio-vga': virtio_vga_ss}

  if virgl.found() and opengl.found()
    virtio_vga_gl_ss = ss.source_set()
    virtio_vga_gl_ss.add(when: ['CONFIG_VIRTIO_VGA', virgl, opengl],
                         if_true: [files('virtio-vga-gl.c'), pixman])
    virtio_vga_gl_ss.add(when: 'CONFIG_ACPI', if_true: files('acpi-vga.c'))
    hw_display_modules += {'virtio-vga-gl': virtio_vga_gl_ss}
  endif

  if rutabaga.found()
    virtio_vga_rutabaga_ss = ss.source_set()
    virtio_vga_rutabaga_ss.add(when: ['CONFIG_VIRTIO_VGA', rutabaga],
                               if_true: [files('virtio-vga-rutabaga.c'), pixman])
    virtio_vga_rutabaga_ss.add(when: 'CONFIG_ACPI', if_true: files('acpi-vga.c'))
    hw_display_modules += {'virtio-vga-rutabaga': virtio_vga_rutabaga_ss}
  endif
endif

system_ss.add(when: 'CONFIG_OMAP', if_true: files('omap_lcdc.c'))

modules += { 'hw-display': hw_display_modules }
