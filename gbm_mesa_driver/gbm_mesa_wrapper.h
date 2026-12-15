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

#pragma once

#include <stdbool.h>
#include <stdint.h>

struct gbm_device;
struct gbm_bo;

struct alloc_args {
	struct gbm_device *gbm;
	uint32_t width;
	uint32_t height;
	uint32_t drm_format;
	bool use_scanout;
	bool force_linear;
	bool needs_map_stride;
	int out_fd;
	uint32_t out_stride;
	uint64_t out_modifier;
	uint32_t out_map_stride;
};

struct gbm_ops {
	uint32_t (*get_gbm_format)(uint32_t drm_format);

	struct gbm_device *(*dev_create)(int fd);

	void (*dev_destroy)(struct gbm_device *gbm);

	// ALLOCATOR ONLY
	int (*alloc)(struct alloc_args *args);

	// MAPPER ONLY
	struct gbm_bo *(*import)(struct gbm_device *gbm, int buf_fd, uint32_t width,
				 uint32_t height, uint32_t stride, uint64_t modifier,
				 uint32_t drm_format);

	void (*free)(struct gbm_bo *bo);

	void (*map)(struct gbm_bo *bo, int w, int h, void **addr, void **map_data);

	void (*unmap)(struct gbm_bo *bo, void *map_data);
};

// Keep the original ops table usable by older gralloc modules. A one-shot
// transfer needs the pitch returned by Mesa, which the old map callback drops.
struct gbm_transfer_args {
	uint32_t width;
	uint32_t height;
	uint32_t row_bytes;
	uint32_t stride;
	void *addr;
	bool upload;
};

// Optional CPU mapping support, looked up separately from the legacy table.
struct gbm_cpu_ops {
	bool (*is_linear)(struct gbm_bo *bo, uint32_t stride);
	int (*transfer)(struct gbm_bo *bo, const struct gbm_transfer_args *args);
};
