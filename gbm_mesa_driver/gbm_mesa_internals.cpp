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
	struct gbm_device *gbm_dev = nullptr;
	void *dl_handle = nullptr;

	UniqueFd gbm_node_fd;
	uint32_t yuv_plane_alignment = 1;
};

struct GbmMesaDriverPriv {
	std::shared_ptr<GbmMesaDriver> gbm_mesa_drv;
};

// The allocator can receive several Binder requests at once. The Mesa wrapper
// caches modifiers process-wide and its stride probe maps and unmaps through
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
// can reuse a VMA for another import of the same dma-buf, so the image that
// created the Mesa map cookie must live until that VMA is unmapped.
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
	void *cookie = nullptr;
	UniqueFd direct_fd{};
};

struct GbmMesaBoPriv {
	std::shared_ptr<GbmMesaImage> image;
	uint32_t map_stride = 0;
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
	if (!view->packed) {
		if (!data || format != DRM_FORMAT_R8)
			return 0;
		size_t size;
		int err = dma_buf_size(data->fds[0], &size);
		if (err)
			return err;
		const uint64_t pitch = data->strides[0];
		if (!width || !height || height > INT32_MAX || pitch < width || pitch > INT32_MAX ||
		    data->offsets[0] + (height - 1) * pitch + width > size)
			return -EINVAL;

		// Cover the complete storage row when possible. Even older wrappers
		// then enforce an exact pitch for a multi-row R8 mapping.
		if (height * pitch <= size)
			view->width = pitch;
		return 0;
	}
	if (!width || !height || width > INT32_MAX / drv_bytes_per_pixel_from_format(format, 0) ||
	    height > INT32_MAX)
		return -EINVAL;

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
		// Both Android plane layouts and native R8 use the storage pitch.
		.needs_map_stride = view.format != DRM_FORMAT_R8 && (use_flags & BO_USE_SW_MASK),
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

	// Packed logical planes are contiguous across physical R8 rows. Padding
	// between those rows cannot be represented by the Android plane layout.
	if (view.packed &&
	    (alloc_args.out_stride < view.width || (view.height > 1 && alloc_args.out_stride != view.width))) {
		close(alloc_args.out_fd);
		drv_loge("Unexpected packed R8 pitch %u (expected %u)", alloc_args.out_stride,
			 view.width);
		return -EINVAL;
	}
	if (!view.has_logical_planes)
		drv_bo_from_format(bo, alloc_args.out_stride, alloc_args.height, format);

	drv_logv("Allocated: %dx%d, stride: %d, map_stride: %d", width, height,
		 alloc_args.out_stride, alloc_args.out_map_stride);

	auto priv = std::make_unique<GbmMesaBoPriv>();
	priv->fds[0] = UniqueFd(alloc_args.out_fd);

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

	priv->map_stride = alloc_args.out_map_stride;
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
		priv->image = std::make_shared<GbmMesaImage>(drv, image, view, data->format_modifier);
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

// Packed views start at byte zero. The wrapper cannot describe a nonzero
// native offset or guarantee the pitch of a partial R8 row on older images.
static bool can_map_via_mesa(const struct bo *bo, const GbmMesaView &view)
{
	if (view.packed)
		return true;
	if (bo->meta.offsets[0])
		return false;
	return view.format != DRM_FORMAT_R8 || view.width == bo->meta.strides[0];
}

bool gbm_mesa_bo_can_share_mapping(const struct bo *bo, const struct vma *vma)
{
	const auto &image = static_cast<const GbmMesaBoPriv *>(bo->priv)->image;
	const auto &mapping = *static_cast<const GbmMesaMapping *>(vma->priv);
	const auto &mapped = *mapping.image;
	// An alias must satisfy the same constraints as a fresh map.
	return image && (mapping.direct_fd || can_map_via_mesa(bo, image->view)) &&
	       image->modifier == mapped.modifier && image->view.format == mapped.view.format &&
	       image->view.packed == mapped.view.packed && image->view.width == mapped.view.width &&
	       image->view.height == mapped.view.height && bo->meta.strides[0] == vma->map_strides[0];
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

int gbm_mesa_bo_sync_mapped(struct vma *vma)
{
	const auto &mapping = *static_cast<const GbmMesaMapping *>(vma->priv);
	if (!mapping.direct_fd)
		return 0;

	// Flush and reread leave the pointer valid for continued CPU access.
	const int fd = mapping.direct_fd.Get();
	int ret = sync_dma_buf(fd, vma->map_flags, DMA_BUF_SYNC_END);
	return ret ? ret : sync_dma_buf(fd, vma->map_flags, DMA_BUF_SYNC_START);
}

// A linear R8 plane can be mapped in place even when Mesa stages it with
// longer rows. Keep the dma-buf open until the last alias ends CPU access.
static void *map_linear_r8(int fd, size_t length, uint32_t flags, GbmMesaMapping *mapping)
{
	UniqueFd owned(fcntl(fd, F_DUPFD_CLOEXEC, 0));
	if (!owned)
		return MAP_FAILED;
	void *addr = mmap(nullptr, length, drv_get_prot(flags), MAP_SHARED, fd, 0);
	if (addr == MAP_FAILED)
		return MAP_FAILED;

	struct pollfd pfd = {};
	pfd.fd = fd;
	pfd.events = (flags & BO_MAP_WRITE) ? POLLOUT : POLLIN;
	int ret;
	do {
		ret = poll(&pfd, 1, -1);
	} while (ret < 0 && (errno == EINTR || errno == EAGAIN));
	if (ret <= 0 || !(pfd.events & pfd.revents) || sync_dma_buf(fd, flags, DMA_BUF_SYNC_START)) {
		munmap(addr, length);
		return MAP_FAILED;
	}
	mapping->direct_fd = std::move(owned);
	return addr;
}

void *gbm_mesa_bo_map(struct bo *bo, struct vma *vma, size_t plane, uint32_t map_flags)
{
	auto priv = (GbmMesaBoPriv *)bo->priv;
	if (!priv->image)
		return MAP_FAILED;

	vma->length = bo->meta.total_size + bo->meta.offsets[0];
	std::unique_ptr<GbmMesaMapping> mapping(new (std::nothrow) GbmMesaMapping{priv->image});
	if (!mapping)
		return MAP_FAILED;
	const auto &image = *mapping->image;
	void *buf = MAP_FAILED;
	if (image.view.format == DRM_FORMAT_R8 && !image.view.packed &&
	    image.modifier == DRM_FORMAT_MOD_LINEAR)
		buf = map_linear_r8(priv->fds[0].Get(), vma->length, map_flags, mapping.get());

	// Some exporters only support mapping through Mesa.
	if (buf == MAP_FAILED && can_map_via_mesa(bo, image.view)) {
		std::lock_guard<std::mutex> lock(gbm_mesa_context_mutex);
		image.drv->wrapper->map(image.bo, image.view.width, image.view.height, &buf,
				       &mapping->cookie);
	}
	if (buf != MAP_FAILED)
		vma->priv = mapping.release();

	return buf;
}

int gbm_mesa_bo_unmap(struct bo *, struct vma *vma)
{
	// The final caller can be a different import, or an object whose
	// bo_release already ran. Always use the original image and its cookie.
	std::unique_ptr<GbmMesaMapping> mapping(static_cast<GbmMesaMapping *>(vma->priv));
	vma->priv = nullptr;
	if (mapping->direct_fd) {
		int ret = sync_dma_buf(mapping->direct_fd.Get(), vma->map_flags, DMA_BUF_SYNC_END);
		if (ret)
			drv_loge("Failed to end dma-buf CPU access: %s", strerror(-ret));
		return munmap(vma->addr, vma->length);
	}
	std::lock_guard<std::mutex> lock(gbm_mesa_context_mutex);
	mapping->image->drv->wrapper->unmap(mapping->image->bo, mapping->cookie);
	return 0;
}

uint32_t gbm_mesa_bo_get_map_stride(struct bo *bo)
{
	auto priv = (GbmMesaBoPriv *)bo->priv;

	return priv->map_stride;
}
