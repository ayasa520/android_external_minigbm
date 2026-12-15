/*
 * Copyright (C) 2021-2022 Roman Stratiienko (r.stratiienko@gmail.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#define LOG_TAG "GBM-MESA-GRALLOC"

extern "C" {
#include "drv_helpers.h"
}

#include "../drv.h"
#include "gbm_mesa_wrapper.h"

#include "UniqueFd.h"
#include "drv_priv.h"
#include "util.h"
#include <algorithm>
#include <array>
#include <cutils/properties.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <functional>
#include <gbm.h>
#include <glob.h>
#include <iterator>
#include <linux/dma-buf.h>
#include <log/log.h>
#include <memory>
#include <mutex>
#include <new>
#include <poll.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <sys/types.h>
#include <unistd.h>
#include <utility>
#include <vector>
#include <xf86drm.h>
#include <xf86drmMode.h>

#define GBM_WRAPPER_NAME "libgbm_mesa_wrapper.so"
#define GBM_GET_OPS_SYMBOL "get_gbm_ops"

void gbm_mesa_resolve_format_and_use_flags(struct driver *drv, uint32_t format, uint64_t use_flags,
					   uint32_t *out_format, uint64_t *out_use_flags)
{
	*out_format = format;
	*out_use_flags = use_flags;
	switch (format) {
	case DRM_FORMAT_FLEX_IMPLEMENTATION_DEFINED:
		/* Camera subsystem requires NV12. */
		if (use_flags & (BO_USE_CAMERA_READ | BO_USE_CAMERA_WRITE)) {
			*out_format = DRM_FORMAT_NV12;
		} else {
			/*HACK: See b/28671744 */
			*out_format = DRM_FORMAT_XBGR8888;
		}
		break;
	case DRM_FORMAT_FLEX_YCbCr_420_888:
		*out_format = DRM_FORMAT_NV12;
		break;
	case DRM_FORMAT_BGR565:
		/* mesa3d doesn't support BGR565 */
		*out_format = DRM_FORMAT_RGB565;
		break;
	}
}

static const uint32_t scanout_render_formats[] = { DRM_FORMAT_ARGB8888, DRM_FORMAT_XRGB8888,
						   DRM_FORMAT_ABGR8888, DRM_FORMAT_XBGR8888,
						   DRM_FORMAT_RGB565 };

static const uint32_t texture_only_formats[] = { DRM_FORMAT_NV12, DRM_FORMAT_NV21,
						 DRM_FORMAT_YVU420, DRM_FORMAT_YVU420_ANDROID };

static struct format_metadata linear_metadata = { 1, 0, DRM_FORMAT_MOD_LINEAR };

int gbm_mesa_driver_init(struct driver *drv)
{
	drv_add_combinations(drv, scanout_render_formats, ARRAY_SIZE(scanout_render_formats),
			     &linear_metadata, BO_USE_RENDER_MASK | BO_USE_SCANOUT);

	drv_add_combinations(drv, texture_only_formats, ARRAY_SIZE(texture_only_formats),
			     &linear_metadata, BO_USE_TEXTURE_MASK | BO_USE_SCANOUT);

	drv_add_combination(drv, DRM_FORMAT_R8, &linear_metadata, BO_USE_SW_MASK | BO_USE_LINEAR);

	// Fixes android.hardware.cts.HardwareBufferTest#testCreate CTS test
	drv_add_combination(drv, DRM_FORMAT_BGR888, &linear_metadata, BO_USE_SW_MASK);

	drv_modify_combination(drv, DRM_FORMAT_NV12, &linear_metadata,
			       BO_USE_HW_VIDEO_ENCODER | BO_USE_HW_VIDEO_DECODER |
				   BO_USE_CAMERA_READ | BO_USE_CAMERA_WRITE);
	drv_modify_combination(drv, DRM_FORMAT_NV21, &linear_metadata, BO_USE_HW_VIDEO_ENCODER);

	/*
	 * R8 format is used for Android's HAL_PIXEL_FORMAT_BLOB and is used for JPEG snapshots
	 * from camera and input/output from hardware decoder/encoder.
	 */
	drv_modify_combination(drv, DRM_FORMAT_R8, &linear_metadata,
			       BO_USE_CAMERA_READ | BO_USE_CAMERA_WRITE | BO_USE_HW_VIDEO_DECODER |
				   BO_USE_HW_VIDEO_ENCODER);

	/*
	 * Android also frequently requests YV12 formats for some camera implementations
	 * (including the external provider implmenetation).
	 */
	drv_modify_combination(drv, DRM_FORMAT_YVU420_ANDROID, &linear_metadata,
			       BO_USE_CAMERA_READ | BO_USE_CAMERA_WRITE);

	return drv_modify_linear_combinations(drv);
}

struct GbmMesaDriver {
	~GbmMesaDriver()
	{
		if (gbm_dev)
			wrapper->dev_destroy(gbm_dev);

		if (dl_handle)
			dlclose(dl_handle);
	}

	struct gbm_ops *wrapper = nullptr;
	const struct gbm_cpu_ops *cpu = nullptr;
	struct gbm_device *gbm_dev = nullptr;
	void *dl_handle = nullptr;

	UniqueFd gbm_node_fd;
	uint32_t yuv_plane_alignment = 1;
};

struct GbmMesaDriverPriv {
	std::shared_ptr<GbmMesaDriver> gbm_mesa_drv;
};

// The allocator can receive several Binder requests at once. The Mesa wrapper
// caches modifiers process-wide and its transfers map and unmap through
// the GBM device's shared DRI context. Serialize calls which initialize that
// state or issue work on the mapping context. The lock is released before
// clients access mapped pixels; buffer ownership is still managed by gralloc.
static std::mutex gbm_mesa_context_mutex;

static std::string drm_driver_name(int fd)
{
	drmVersionPtr version = drmGetVersion(fd);
	if (!version)
		return {};
	std::string name = version->name ? version->name : "";
	drmFreeVersion(version);
	return name;
}

/*
 * Check if target device has KMS.
 */
int is_kms_dev(int fd)
{
	auto res = drmModeGetResources(fd);
	if (!res)
		return false;

	bool is_kms = res->count_crtcs > 0 && res->count_connectors > 0 && res->count_encoders > 0;

	drmModeFreeResources(res);

	return is_kms;
}

/*
 * Search for a KMS device. Return opened file descriptor on success.
 */
int open_drm_dev(bool card_node, std::function<bool(int, bool, std::string)> found)
{
	glob_t glob_buf;
	memset(&glob_buf, 0, sizeof(glob_buf));
	int fd;
	const char *pattern = card_node ? "/dev/dri/card*" : "/dev/dri/renderD*";

	int ret = glob(pattern, 0, NULL, &glob_buf);
	if (ret) {
		globfree(&glob_buf);
		return -EINVAL;
	}

	for (size_t i = 0; i < glob_buf.gl_pathc; ++i) {
		fd = open(glob_buf.gl_pathv[i], O_RDWR | O_CLOEXEC);
		if (fd < 0) {
			drv_loge("Unable to open %s with error %s", glob_buf.gl_pathv[i],
				 strerror(errno));
			continue;
		}

		if (found(fd, is_kms_dev(fd), drm_driver_name(fd)))
			continue;

		close(fd);
		fd = 0;
	}

	globfree(&glob_buf);

	return 0;
}

static std::shared_ptr<GbmMesaDriver> gbm_mesa_get_or_init_driver(struct driver *drv)
{
	if (drv->priv)
		return static_cast<GbmMesaDriverPriv *>(drv->priv)->gbm_mesa_drv;

	auto gbm_mesa_drv = std::make_shared<GbmMesaDriver>();

	char path[PROPERTY_VALUE_MAX];
	if (property_get("gralloc.gbm.device", path, NULL) > 0) {
		drv_logi("Using device %s as requested by gralloc.gbm.device\n", path);
		gbm_mesa_drv->gbm_node_fd = UniqueFd(open(path, O_RDWR | O_CLOEXEC));
	}

	std::string name;
	if (gbm_mesa_drv->gbm_node_fd) {
		name = drm_driver_name(gbm_mesa_drv->gbm_node_fd.Get());
	} else {
		open_drm_dev(false, [&](int fd, bool, std::string driver) {
			if (gbm_mesa_drv->gbm_node_fd)
				return false;

			drv_logi("Found GPU %s\n", driver.c_str());
			name = std::move(driver);
			gbm_mesa_drv->gbm_node_fd = UniqueFd(fd);
			return true;
		});
	}

	if (!gbm_mesa_drv->gbm_node_fd) {
		drv_loge("Unable to find or open DRM node");
		return nullptr;
	}

	// Turnip validates the byte pitch of each imported linear plane.
	if (name == "msm" || name == "msm_drm")
		gbm_mesa_drv->yuv_plane_alignment = 64;

	gbm_mesa_drv->dl_handle = dlopen(GBM_WRAPPER_NAME, RTLD_NOW);
	if (gbm_mesa_drv->dl_handle == nullptr) {
		drv_loge("%s", dlerror());
		drv_loge("Unable to open '%s' shared library", GBM_WRAPPER_NAME);
		return nullptr;
	}

	auto get_gbm_ops =
	    (struct gbm_ops * (*)(void)) dlsym(gbm_mesa_drv->dl_handle, GBM_GET_OPS_SYMBOL);
	if (get_gbm_ops == nullptr) {
		drv_loge("Unable to find '%s' symbol", GBM_GET_OPS_SYMBOL);
		return nullptr;
	}

	gbm_mesa_drv->wrapper = get_gbm_ops();
	if (gbm_mesa_drv->wrapper == nullptr) {
		drv_loge("Unable to get wrapper ops");
		return nullptr;
	}

	// Older wrappers can still allocate and import directly mappable buffers.
	gbm_mesa_drv->cpu = static_cast<const struct gbm_cpu_ops *>(
	    dlsym(gbm_mesa_drv->dl_handle, "gbm_mesa_cpu_ops"));

	gbm_mesa_drv->gbm_dev =
	    gbm_mesa_drv->wrapper->dev_create(gbm_mesa_drv->gbm_node_fd.Get());
	if (!gbm_mesa_drv->gbm_dev) {
		drv_loge("Unable to create gbm_mesa driver");
		return nullptr;
	}

	drv->priv = new GbmMesaDriverPriv{gbm_mesa_drv};
	return gbm_mesa_drv;
}

void gbm_mesa_driver_close(struct driver *drv)
{
	if (drv->priv) {
		delete (GbmMesaDriverPriv *)(drv->priv);
		drv->priv = nullptr;
	}
}

struct GbmMesaView {
	static constexpr uint32_t row_bytes = 4096;
	uint32_t width;
	uint32_t height;
	uint32_t format;
	bool has_logical_planes;
	bool packed;
};

// Each CPU-visible import gets its own GBM image. The common mapping cache
// can reuse a VMA for another import of the same dma-buf. Keep the original
// image for transfers even if that import is released before the final unmap.
struct GbmMesaImage {
	GbmMesaImage(const std::shared_ptr<GbmMesaDriver> &driver, struct gbm_bo *object,
		     const GbmMesaView &layout, uint64_t mod)
	    : drv(driver), bo(object), view(layout), modifier(mod) {}

	~GbmMesaImage()
	{
		std::lock_guard<std::mutex> lock(gbm_mesa_context_mutex);
		drv->wrapper->free(bo);
	}

	GbmMesaImage(const GbmMesaImage &) = delete;
	GbmMesaImage &operator=(const GbmMesaImage &) = delete;
	std::shared_ptr<GbmMesaDriver> drv;
	struct gbm_bo *bo;
	GbmMesaView view;
	uint64_t modifier;
};

struct GbmMesaMapping {
	std::shared_ptr<GbmMesaImage> image;
	UniqueFd direct_fd{};
	int access_error = 0;
};

struct GbmMesaBoPriv {
	std::shared_ptr<GbmMesaImage> image;
	UniqueFd fds[DRV_MAX_PLANES];
};

static int gbm_mesa_inode_to_handle(struct bo *bo, const GbmMesaBoPriv &priv, bool shared_fd)
{
	// minigbm keys buffer references by handle. The Mesa wrapper stores
	// only one dma-buf in a CPU mapping, even for several logical planes.
	struct stat first = {};
	for (size_t plane = 0; plane < bo->meta.num_planes; plane++) {
		struct stat sb;
		if (fstat(priv.fds[plane].Get(), &sb))
			return -errno;
		if (!plane)
			first = sb;
		else if (shared_fd && (sb.st_dev != first.st_dev || sb.st_ino != first.st_ino)) {
			drv_loge("Packed plane %zu belongs to a different dma-buf", plane);
			return -EINVAL;
		}
		bo->handles[plane].u64 = sb.st_ino;
	}
	return 0;
}

// dma-buf exposes its allocation size through SEEK_END, not necessarily st_size.
static int dma_buf_size(int fd, size_t *size)
{
	const off_t end = lseek(fd, 0, SEEK_END);
	if (end < 0)
		return -errno;
	if (lseek(fd, 0, SEEK_SET) < 0)
		return -errno;
	if (!end)
		return -EINVAL;
	if (static_cast<uint64_t>(end) > SIZE_MAX)
		return -EOVERFLOW;
	*size = static_cast<size_t>(end);
	return 0;
}

// Plane strides and offsets in an imported handle belong to the producer.
// Gaps between planes and longer rows are valid; every visible sample must
// still fall within the one R8 mapping exposed to gralloc.
static int packed_span(const struct bo *bo, const uint32_t *strides, const uint32_t *offsets,
		       uint64_t capacity, uint64_t *bytes)
{
	// Minimum visible width excludes Android YV12's allocator alignment.
	const uint32_t format = drv_get_standard_fourcc(bo->meta.format);
	uint64_t visible_end = 0;
	uint64_t row_end = 0;
	for (size_t plane = 0; plane < bo->meta.num_planes; plane++) {
		const uint32_t row_bytes = drv_stride_from_format(format, bo->meta.width, plane);
		const uint32_t rows = drv_height_from_format(format, bo->meta.height, plane);
		const uint64_t pitch = strides[plane];
		if (!rows || !row_bytes || pitch < row_bytes || offsets[plane] < visible_end)
			return -EINVAL;
		const uint64_t last_row = offsets[plane] + (rows - 1) * pitch;
		visible_end = last_row + row_bytes;
		row_end = last_row + pitch;
	}
	if (!visible_end || visible_end > capacity)
		return -EINVAL;
	// A producer may omit trailing padding after its last visible row.
	*bytes = std::min(row_end, capacity);
	return 0;
}

// Only allocation chooses plane pitches. Imported layouts belong to their producer.
static uint32_t packed_stride(const GbmMesaDriver &drv, const struct bo *bo)
{
	const auto &meta = bo->meta;
	uint32_t stride = drv_stride_from_format(meta.format, meta.width, 0);
	if (meta.num_planes == 1)
		return stride;

	// An odd-width interleaved chroma row still needs its last complete pair.
	stride = std::max(stride, drv_stride_from_format(meta.format, meta.width, 1));
	if (!(meta.use_flags & (BO_USE_TEXTURE | BO_USE_SCANOUT)) || drv.yuv_plane_alignment == 1)
		return stride;

	// The YV12 chroma pitch is half the luma pitch. NV12 and NV21 share a pitch.
	const uint32_t alignment = drv.yuv_plane_alignment * (meta.num_planes == 3 ? 2 : 1);
	return ALIGN(stride, alignment);
}

static int backing_view(const GbmMesaDriver &drv, struct bo *bo,
			const struct drv_import_fd_data *data, GbmMesaView *view)
{
	const uint32_t width = bo->meta.width, height = bo->meta.height, format = bo->meta.format;
	// The wrapper has a two-channel GBM alias for Android YV12. EGL imports
	// the Android handle as DRM YVU420 and needs descriptors for Y, V and U.
	// Keep that three-plane description even when the storage is one dma-buf.
	const bool logical = format == DRM_FORMAT_YVU420_ANDROID ||
			     !drv.wrapper->get_gbm_format(format);
	*view = {width, height, format, logical, logical || (format == DRM_FORMAT_R8 && height == 1)};
	if (!width || !height || width > INT32_MAX / drv_bytes_per_pixel_from_format(format, 0) ||
	    height > INT32_MAX)
		return -EINVAL;
	if (!view->packed) {
		if (!data)
			return 0;
		const uint32_t row = drv_stride_from_format(format, width, 0);
		const uint64_t pitch = data->strides[0];
		if (pitch < row || pitch > INT32_MAX)
			return -EINVAL;
		if (format != DRM_FORMAT_R8 && data->format_modifier != DRM_FORMAT_MOD_LINEAR)
			return 0;
		size_t size;
		int err = dma_buf_size(data->fds[0], &size);
		if (err)
			return err;
		if (data->offsets[0] + (height - 1) * pitch + row > size)
			return -EINVAL;
		return 0;
	}

	uint64_t bytes = width;
	size_t capacity = UINT32_MAX;
	if (data) {
		int err = dma_buf_size(data->fds[0], &capacity);
		if (err)
			return err;
		if (data->format_modifier != DRM_FORMAT_MOD_LINEAR &&
		    data->format_modifier != DRM_FORMAT_MOD_INVALID)
			return -EINVAL;
	}
	if (logical) {
		if (!data)
			drv_bo_from_format(bo, packed_stride(drv, bo), height, format);
		int err = packed_span(bo, data ? data->strides : bo->meta.strides,
				      data ? data->offsets : bo->meta.offsets, capacity, &bytes);
		if (err)
			return err;
	} else if (data) {
		// A BLOB's logical width counts bytes from the transported plane offset.
		bytes += data->offsets[0];
	}

	const uint64_t rows = DIV_ROUND_UP(bytes, GbmMesaView::row_bytes);
	if (!rows || rows * GbmMesaView::row_bytes > std::min<uint64_t>(capacity, UINT32_MAX))
		return -EINVAL;
	view->width = GbmMesaView::row_bytes;
	view->height = static_cast<uint32_t>(rows);
	view->format = DRM_FORMAT_R8;
	return 0;
}

int gbm_mesa_bo_create(struct bo *bo, uint32_t width, uint32_t height, uint32_t format,
		       uint64_t use_flags)
{
	std::lock_guard<std::mutex> lock(gbm_mesa_context_mutex);
	auto drv = gbm_mesa_get_or_init_driver(bo->drv);
	if (drv == nullptr) {
		drv_loge("Failed to init gbm driver");
		return -EINVAL;
	}

	auto wr = drv->wrapper;

	GbmMesaView view;
	int err = backing_view(*drv, bo, nullptr, &view);
	if (err) {
		drv_loge("Invalid buffer layout for format %#x %ux%u", format, width, height);
		return err;
	}
	struct alloc_args alloc_args = {
		.gbm = drv->gbm_dev,
		.width = view.width,
		.height = view.height,
		.drm_format = view.format,
		.use_scanout = (use_flags & BO_USE_SCANOUT) != 0,
		.force_linear = view.packed || (use_flags & BO_USE_SW_MASK) != 0,
		// Both direct maps and staged transfers expose the storage pitch.
		.needs_map_stride = false,
	};

	err = wr->alloc(&alloc_args);

	// With scarce contiguous memory, ARM drivers may still allocate a
	// composition buffer once the scanout constraint is dropped.
	if (err && alloc_args.use_scanout) {
		drv_loge("Failed to allocate for scanout, trying non-scanout");
		alloc_args.use_scanout = false;
		err = wr->alloc(&alloc_args);
	}

	if (err) {
		drv_loge("Failed to allocate buffer");
		return err;
	}

	auto priv = std::make_unique<GbmMesaBoPriv>();
	priv->fds[0] = UniqueFd(alloc_args.out_fd);

	// Packed logical planes are contiguous across physical R8 rows. Padding
	// between those rows cannot be represented by the Android plane layout.
	if (view.packed && (alloc_args.out_stride < view.width ||
			    (view.height > 1 && alloc_args.out_stride != view.width))) {
		drv_loge("Unexpected packed R8 pitch %u (expected %u)", alloc_args.out_stride,
			 view.width);
		return -EINVAL;
	}
	if (!view.has_logical_planes) {
		// A one-row R8, Y8 or BLOB may span many physical R8 rows.
		// Report a single stride covering that entire logical row.
		const uint64_t bytes = uint64_t(alloc_args.out_stride) * view.height;
		if (bytes > UINT32_MAX)
			return -EOVERFLOW;
		const uint32_t stride = view.packed ? uint32_t(bytes) : alloc_args.out_stride;
		drv_bo_from_format(bo, stride, height, format);
	}

	drv_logv("Allocated: %dx%d, stride: %d", width, height, alloc_args.out_stride);

	// AllocationSize includes the last R8 row's padding and any further
	// driver alignment. Keep the logical per-plane sizes unchanged.
	err = dma_buf_size(alloc_args.out_fd, &bo->meta.total_size);
	if (err)
		return err;
	if (view.packed && bo->meta.total_size < static_cast<uint64_t>(view.width) * view.height)
		return -EINVAL;

	// Android sends one descriptor per logical plane over Binder. Duplicate
	// the backing fd so each plane has independent ownership during cleanup.
	for (size_t plane = 1; plane < bo->meta.num_planes; plane++) {
		priv->fds[plane] = UniqueFd(fcntl(alloc_args.out_fd, F_DUPFD_CLOEXEC, 0));
		if (!priv->fds[plane])
			return -errno;
	}

	bo->meta.format_modifier = alloc_args.out_modifier;

	err = gbm_mesa_inode_to_handle(bo, *priv, false);
	if (err)
		return err;
	bo->priv = priv.release();

	return 0;
}

int gbm_mesa_bo_import(struct bo *bo, struct drv_import_fd_data *data)
{
	if (bo->priv) {
		drv_loge("%s bo isn't empty", __func__);
		return -EINVAL;
	}
	auto priv = std::make_unique<GbmMesaBoPriv>();
	for (size_t plane = 0; plane < bo->meta.num_planes; plane++) {
		priv->fds[plane] = UniqueFd(fcntl(data->fds[plane], F_DUPFD_CLOEXEC, 0));
		if (!priv->fds[plane])
			return -errno;
	}

	const bool cpu_visible = (data->use_flags & BO_USE_SW_MASK) != 0;
	int err = gbm_mesa_inode_to_handle(bo, *priv, cpu_visible);
	if (err)
		return err;
	if (cpu_visible) {
		std::lock_guard<std::mutex> lock(gbm_mesa_context_mutex);
		auto drv = gbm_mesa_get_or_init_driver(bo->drv);
		if (!drv)
			return -ENODEV;
		GbmMesaView view;
		err = backing_view(*drv, bo, data, &view);
		if (err) {
			drv_loge("Invalid imported layout for format %#x %ux%u", data->format,
				 data->width, data->height);
			return err;
		}
		const uint32_t pitch = view.packed ? view.width : data->strides[0];
		struct gbm_bo *image = drv->wrapper->import(drv->gbm_dev, data->fds[0], view.width,
							    view.height, pitch, data->format_modifier,
							    view.format);
		if (!image) {
			drv_loge("Could not import format %#x as %#x %ux%u, pitch %u",
				 data->format, view.format, view.width, view.height, pitch);
			return -EINVAL;
		}
		// An implicit modifier alone says nothing about tiling. In particular,
		// a BLOB can use an in-place map if Mesa confirms the packed layout.
		uint64_t modifier = data->format_modifier;
		if (view.packed && modifier == DRM_FORMAT_MOD_INVALID && drv->cpu &&
		    drv->cpu->is_linear(image, pitch))
			modifier = DRM_FORMAT_MOD_LINEAR;
		priv->image = std::make_shared<GbmMesaImage>(drv, image, view, modifier);
	}

	bo->priv = priv.release();

	return 0;
}

int gbm_mesa_bo_release(struct bo *bo)
{
	if (bo->priv) {
		delete (GbmMesaBoPriv *)(bo->priv);
		bo->priv = nullptr;
	}
	return 0;
}

int gbm_mesa_bo_get_plane_fd(struct bo *bo, size_t plane)
{
	return dup(((GbmMesaBoPriv *)bo->priv)->fds[plane].Get());
}

// Packed views cover the whole byte range from zero. A native view with
// a leading offset needs a direct mapping and a validated R8 span.
static bool can_map(const struct bo *bo, const GbmMesaView &view, bool direct)
{
	return view.packed || !bo->meta.offsets[0] || (direct && view.format == DRM_FORMAT_R8);
}

bool gbm_mesa_bo_can_share_mapping(const struct bo *bo, const struct vma *vma)
{
	const auto &image = static_cast<const GbmMesaBoPriv *>(bo->priv)->image;
	const auto &mapping = *static_cast<const GbmMesaMapping *>(vma->priv);
	const auto &mapped = *mapping.image;
	// An alias must satisfy the same constraints as a fresh map.
	return image && !mapping.access_error &&
	       can_map(bo, image->view, bool(mapping.direct_fd)) &&
	       image->modifier == mapped.modifier && image->view.format == mapped.view.format &&
	       image->view.packed == mapped.view.packed && image->view.width == mapped.view.width &&
	       image->view.height == mapped.view.height &&
	       bo->meta.strides[0] == vma->map_strides[0];
}

static int sync_dma_buf(int fd, uint32_t flags, uint64_t phase)
{
	struct dma_buf_sync sync = { .flags = phase };
	if (flags & BO_MAP_READ)
		sync.flags |= DMA_BUF_SYNC_READ;
	if (flags & BO_MAP_WRITE)
		sync.flags |= DMA_BUF_SYNC_WRITE;
	int ret;
	do {
		ret = ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync);
	} while (ret && (errno == EINTR || errno == EAGAIN));
	return ret ? -errno : 0;
}

static int begin_cpu_access(int fd, uint32_t flags)
{
	struct pollfd pfd = {};
	pfd.fd = fd;
	pfd.events = (flags & BO_MAP_WRITE) ? POLLOUT : POLLIN;
	int ret;
	do {
		ret = poll(&pfd, 1, -1);
	} while (ret < 0 && (errno == EINTR || errno == EAGAIN));
	if (ret < 0)
		return -errno;
	if (!(pfd.revents & pfd.events) || (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)))
		return -EIO;
	return sync_dma_buf(fd, flags, DMA_BUF_SYNC_START);
}

static void *map_linear(const GbmMesaImage &image, int fd, size_t length, uint32_t flags)
{
	const int prot = drv_get_prot(flags);
	void *addr = mmap(nullptr, length, prot, MAP_SHARED, fd, 0);
	if (addr != MAP_FAILED || errno != EINVAL)
		return addr;

	// Some msm exporters reject mmap until the first GBM map. Map the
	// smallest region once, without using its address or assuming a pitch.
	void *probe = nullptr, *cookie = nullptr;
	{
		std::lock_guard<std::mutex> lock(gbm_mesa_context_mutex);
		image.drv->wrapper->map(image.bo, 1, 1, &probe, &cookie);
		if (!probe || probe == MAP_FAILED)
			return MAP_FAILED;
		image.drv->wrapper->unmap(image.bo, cookie);
	}
	return mmap(nullptr, length, prot, MAP_SHARED, fd, 0);
}

static int transfer(const GbmMesaImage &image, const struct vma *vma, void *addr,
		    uint32_t direction)
{
	const auto &view = image.view;
	struct gbm_transfer_args args = {
		.width = view.width,
		.height = view.height,
		.row_bytes = drv_stride_from_format(view.format, view.width, 0),
		.stride = view.packed ? view.width : vma->map_strides[0],
		.addr = addr,
		.upload = direction == BO_MAP_WRITE,
	};
	std::lock_guard<std::mutex> lock(gbm_mesa_context_mutex);
	return image.drv->cpu->transfer(image.bo, &args);
}

int gbm_mesa_bo_sync_mapped(struct vma *vma, uint32_t direction)
{
	auto &mapping = *static_cast<GbmMesaMapping *>(vma->priv);
	if (!mapping.direct_fd) {
		if (direction == BO_MAP_WRITE && !(vma->map_flags & BO_MAP_WRITE))
			return 0;
		return transfer(*mapping.image, vma, vma->addr, direction);
	}

	// Keep the same pointer and permissions across flush and reread. If
	// restarting failed, retry START without sending an unmatched END.
	const int fd = mapping.direct_fd.Get();
	if (!mapping.access_error) {
		int ret = sync_dma_buf(fd, vma->map_flags, DMA_BUF_SYNC_END);
		if (ret)
			return ret;
	}
	mapping.access_error = begin_cpu_access(fd, vma->map_flags);
	return mapping.access_error;
}

void *gbm_mesa_bo_map(struct bo *bo, struct vma *vma, size_t plane, uint32_t map_flags)
{
	const auto &priv = *static_cast<const GbmMesaBoPriv *>(bo->priv);
	if (!priv.image)
		return MAP_FAILED;

	std::unique_ptr<GbmMesaMapping> mapping(new (std::nothrow) GbmMesaMapping{ priv.image });
	if (!mapping)
		return MAP_FAILED;
	const auto &image = *priv.image;
	const auto &view = image.view;

	// Use the producer's layout directly whenever the exporter permits it.
	// A dma-buf can contain several logical planes backed by one linear R8.
	if (image.modifier == DRM_FORMAT_MOD_LINEAR && can_map(bo, view, true)) {
		const int fd = priv.fds[0].Get();
		vma->length = bo->meta.total_size + bo->meta.offsets[0];
		void *addr = map_linear(image, fd, vma->length, map_flags);
		if (addr != MAP_FAILED) {
			UniqueFd owned(fcntl(fd, F_DUPFD_CLOEXEC, 0));
			int ret = owned ? begin_cpu_access(fd, map_flags) : -errno;
			if (!ret) {
				mapping->direct_fd = std::move(owned);
				vma->priv = mapping.release();
				return addr;
			}
			munmap(addr, vma->length);
			// Fall back only when synchronization is unsupported. An
			// actual I/O failure must reach the caller.
			if (ret != -ENOTTY && ret != -EOPNOTSUPP && ret != -ENOSYS)
				return MAP_FAILED;
		}
	}

	// Mesa can return a new address and pitch on every map. Give the
	// caller stable storage and map the GBM image only for each transfer.
	if ((map_flags & BO_MAP_IN_PLACE) || !can_map(bo, view, false))
		return MAP_FAILED;
	if (!image.drv->cpu) {
		drv_loge("Staged CPU access requires an updated " GBM_WRAPPER_NAME);
		return MAP_FAILED;
	}
	const uint32_t stride = view.packed ? view.width : vma->map_strides[0];
	if (!stride || view.height > SIZE_MAX / stride)
		return MAP_FAILED;
	vma->length = static_cast<size_t>(view.height) * stride;
	void *addr =
	    mmap(nullptr, vma->length, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	if (addr == MAP_FAILED)
		return MAP_FAILED;
	// A write-only lock may change only part of the allocation.
	if (transfer(image, vma, addr, BO_MAP_READ)) {
		munmap(addr, vma->length);
		return MAP_FAILED;
	}
	vma->priv = mapping.release();
	return addr;
}

int gbm_mesa_bo_unmap(struct bo *, struct vma *vma)
{
	// The last reference can belong to another import or a released bo.
	std::unique_ptr<GbmMesaMapping> mapping(static_cast<GbmMesaMapping *>(vma->priv));
	vma->priv = nullptr;
	int ret = mapping->access_error;
	if (mapping->direct_fd) {
		if (!ret)
			ret = sync_dma_buf(mapping->direct_fd.Get(), vma->map_flags,
					   DMA_BUF_SYNC_END);
	} else if (vma->map_flags & BO_MAP_WRITE) {
		ret = transfer(*mapping->image, vma, vma->addr, BO_MAP_WRITE);
	}
	if (munmap(vma->addr, vma->length) && !ret)
		ret = -errno;
	return ret;
}
