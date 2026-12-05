/*
* Copyright (c) 2024 EKA2L1 Team.
*
* This file is part of EKA2L1 project.
*
* This program is free software: you can redistribute it and/or modify
* it under the terms of the GNU General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* This program is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License
* along with this program. If not, see <http://www.gnu.org/licenses/>.
*/

#include <ldd/oldcamera/consts.h>
#include <ldd/oldcamera/oldcamera.h>

#include <kernel/kernel.h>
#include <kernel/process.h>
#include <kernel/thread.h>
#include <kernel/chunk.h>
#include <drivers/camera/camera.h>
#include <drivers/camera/camera_collection.h>
#include <atomic>
#include <mutex>
#include <vector>
#include <kernel/timing.h>
#include <system/epoc.h>
#include <cstring>
#include <cstdlib>
#include <string>

#include <common/log.h>
#include <config/config.h>
#include <utils/err.h>

namespace eka2l1::ldd {
   old_camera_factory::old_camera_factory(kernel_system *kern, system *sys)
       : factory(kern, sys) {
   }

   void old_camera_factory::install() {
       obj_name = OLD_CAMERA_FACTORY_NAME;
   }

   void old_camera_drv_factory::install() {
       obj_name = "camdrv";
   }

   std::unique_ptr<channel> old_camera_factory::make_channel(epoc::version ver) {
       return std::make_unique<old_camera_channel>(kern, sys_, ver);
   }

   static constexpr std::int64_t OLD_CAMERA_FRAME_INTERVAL_US = 66666; // ~15 fps
   static constexpr std::uint32_t OLD_CAMERA_WIDTH = 160;
   static constexpr std::uint32_t OLD_CAMERA_HEIGHT = 120;

   old_camera_channel::old_camera_channel(kernel_system *kern, system *sys, epoc::version ver)
       : channel(kern, sys, ver)
       , timing_(sys->get_ntimer()) {
       frame_evt_ = timing_->register_event("OldCameraFrameDue", [this](std::uint64_t, int) {
           this->kern->lock();
           if (!this->kern->is_wiping() && frame_pending_) {
               deliver_frame();
           }
           this->kern->unlock();
       });
   }

   struct old_camera_channel::host_feed {
       std::mutex lock;
       std::vector<std::uint8_t> yuyv; // OLD_CAMERA_WIDTH x OLD_CAMERA_HEIGHT, 2 bytes per pixel
       bool have_frame = false;
       std::atomic<bool> want{ true };
       std::atomic<bool> stopped{ false };
       bool mirror = false;
   };

   old_camera_channel::~old_camera_channel() {
       if (frame_evt_ >= 0) {
           timing_->unschedule_event(frame_evt_, 0);
           timing_->remove_event(frame_evt_);
       }

       stop_host_camera();
   }

   void old_camera_channel::start_host_camera() {
       if (host_tried_) {
           return;
       }

       host_tried_ = true;

       // EKA2L1_CAM_SOURCE=pattern keeps the synthetic test pattern even when a host camera exists.
       if (const char *source = std::getenv("EKA2L1_CAM_SOURCE")) {
           if (std::strcmp(source, "pattern") == 0) {
               LOG_INFO(LDD_MMCIF, "Old camera: synthetic test pattern requested");
               return;
           }
       }

       drivers::camera::collection *coll = drivers::camera::get_collection();
       if (!coll || (coll->count() == 0)) {
           LOG_INFO(LDD_MMCIF, "Old camera: no host camera, using the test pattern");
           return;
       }

       // EKA2L1_CAM_INDEX picks another host camera (0 is the host's default). The backend logs every camera it
       // finds once ("Camera <index>: <name>"), so the index can be read from the log.
       std::uint32_t camera_index = 0;
       if (const char *index_env = std::getenv("EKA2L1_CAM_INDEX")) {
           camera_index = static_cast<std::uint32_t>(std::strtoul(index_env, nullptr, 10));
           if (camera_index >= coll->count()) {
               LOG_WARN(LDD_MMCIF, "Old camera: EKA2L1_CAM_INDEX {} is out of range ({} cameras), using 0", camera_index, coll->count());
               camera_index = 0;
           }
       }

       std::unique_ptr<drivers::camera::instance> cam = coll->make_camera(camera_index);
       if (!cam || !cam->reserve()) {
           LOG_WARN(LDD_MMCIF, "Old camera: could not reserve host camera {}, using the test pattern", camera_index);
           return;
       }

       auto feed = std::make_shared<host_feed>();
       if (const char *mirror = std::getenv("EKA2L1_CAM_MIRROR")) {
           feed->mirror = (mirror[0] == '1');
       }

       feed->yuyv.resize(OLD_CAMERA_WIDTH * OLD_CAMERA_HEIGHT * 2);

       cam->receive_viewfinder_feed(eka2l1::vec2(static_cast<int>(OLD_CAMERA_WIDTH), static_cast<int>(OLD_CAMERA_HEIGHT)),
           drivers::camera::FRAME_FORMAT_ARGB8888,
           [feed]() {
               return feed->want.load() && !feed->stopped.load();
           },
           [feed](const void *buffer, const std::size_t size, const int error) {
               if (feed->stopped.load() || (error < 0) || !buffer
                   || (size < static_cast<std::size_t>(OLD_CAMERA_WIDTH) * OLD_CAMERA_HEIGHT * 4)) {
                   return;
               }

               if (!feed->want.exchange(false)) {
                   return;
               }

               // The backend hands over R,G,B,A bytes. Convert to BT.601 studio-range YUYV (U on even pixels, V on odd).
               const std::uint8_t *src = reinterpret_cast<const std::uint8_t *>(buffer);
               const std::lock_guard<std::mutex> guard(feed->lock);

               for (std::uint32_t y = 0; y < OLD_CAMERA_HEIGHT; y++) {
                   for (std::uint32_t x = 0; x < OLD_CAMERA_WIDTH; x += 2) {
                       int ys[2], us[2], vs[2];
                       for (int k = 0; k < 2; k++) {
                           const std::uint32_t sx = feed->mirror ? (OLD_CAMERA_WIDTH - 1 - (x + k)) : (x + k);
                           const std::uint8_t *p = src + (static_cast<std::size_t>(y) * OLD_CAMERA_WIDTH + sx) * 4;
                           const int r = p[0], g = p[1], b = p[2];
                           ys[k] = ((66 * r + 129 * g + 25 * b + 128) >> 8) + 16;
                           us[k] = ((-38 * r - 74 * g + 112 * b + 128) >> 8) + 128;
                           vs[k] = ((112 * r - 94 * g - 18 * b + 128) >> 8) + 128;
                       }

                       std::uint8_t *out = feed->yuyv.data() + (static_cast<std::size_t>(y) * OLD_CAMERA_WIDTH + x) * 2;
                       out[0] = static_cast<std::uint8_t>(ys[0]);
                       out[1] = static_cast<std::uint8_t>((us[0] + us[1]) / 2);
                       out[2] = static_cast<std::uint8_t>(ys[1]);
                       out[3] = static_cast<std::uint8_t>((vs[0] + vs[1]) / 2);
                   }
               }

               feed->have_frame = true;
           });

       feed_ = feed;
       host_cam_ = std::move(cam);
       LOG_INFO(LDD_MMCIF, "Old camera: using host camera {} at {}x{}", camera_index, OLD_CAMERA_WIDTH, OLD_CAMERA_HEIGHT);
   }

   void old_camera_channel::stop_host_camera() {
       if (feed_) {
           feed_->stopped.store(true);
       }

       if (host_cam_) {
           host_cam_->stop_viewfinder_feed();
           host_cam_->release();
           host_cam_.reset();
       }

       feed_.reset();
   }

   void old_camera_channel::deliver_frame() {
       // Fill the frame chunk with the newest host frame (or the fallback pattern) and complete the pending request.
       frame_pending_ = false;

       if (!frame_chunk_ || !frame_chunk_->host_base()) {
           return;
       }

       std::uint8_t *px = reinterpret_cast<std::uint8_t *>(frame_chunk_->host_base());

       bool from_host = false;
       if (feed_) {
           const std::lock_guard<std::mutex> guard(feed_->lock);
           if (feed_->have_frame) {
               std::memcpy(px, feed_->yuyv.data(), OLD_CAMERA_WIDTH * OLD_CAMERA_HEIGHT * 2);
               from_host = true;
           }

           feed_->want.store(true); // ask the backend for the next frame
       }

       if (!from_host) {
           // No host camera: scrolling luma ramps with neutral chroma, so the game still gets changing frames.
           for (std::uint32_t y = 0; y < OLD_CAMERA_HEIGHT; y++) {
               for (std::uint32_t x = 0; x < OLD_CAMERA_WIDTH; x++) {
                   std::uint8_t *p = px + (y * OLD_CAMERA_WIDTH + x) * 2;
                   p[0] = static_cast<std::uint8_t>(40 + ((x + frame_counter_ * 2) & 63) * 3);
                   p[1] = 128;
               }
           }
       }

       const std::uint32_t frame_len = OLD_CAMERA_WIDTH * OLD_CAMERA_HEIGHT * 2;
       const std::uint32_t base_addr = frame_chunk_->base(frame_proc_).ptr_address();
       frame_counter_++;

       for (int k = 0; k < 3; k++) {
           if (desc_addrs_[k] > 0x1000) {
               if (std::uint32_t *ds = reinterpret_cast<std::uint32_t *>(frame_proc_->get_ptr_on_addr_space(desc_addrs_[k]))) {
                   ds[0] = 0x10000000 | frame_len;
                   ds[1] = base_addr;
                   ds[2] = frame_counter_;
               }
           }
       }

       pending_info_.complete(epoc::error_none);
   }

   std::int32_t old_camera_channel::do_control(kernel::thread *r, const std::uint32_t n, const eka2l1::ptr<void> arg1,
       const eka2l1::ptr<void> arg2) {
       if (kern->is_eka1()) {
           switch (n) {
           case 0: {
               // The camera server reads a pointer back through the slot named by the first word of arg2. What it is used
               // for is not known; a pointer into the (zeroed) argument block lets the server carry on.
               if (std::uint32_t *w = reinterpret_cast<std::uint32_t *>(r->owning_process()->get_ptr_on_addr_space(arg2.ptr_address()))) {
                   if (std::uint32_t *slot = reinterpret_cast<std::uint32_t *>(r->owning_process()->get_ptr_on_addr_space(w[0]))) {
                       *slot = arg2.ptr_address() + 4;
                   }
               }
               return 0;
           }
           default:
               LOG_TRACE(LDD_MMCIF, "Unimplemented old camera control opcode {} arg1 0x{:x} arg2 0x{:x}", n, arg1.ptr_address(), arg2.ptr_address());
               break;
           }
       }

       return 0;
   }

   std::int32_t old_camera_channel::do_request(epoc::notify_info info, const std::uint32_t n,
       const eka2l1::ptr<void> arg1, const eka2l1::ptr<void> arg2,
       const bool is_supervisor) {
       // The request number is arg1 (n is 0 for this client). From the camldd.ldd DoRequest table: 1 writes 1 to *args[0],
       // 2 sets a parameter, 3 gets one, 4 sets a list; 5 asks for a frame. This is inferred from the ROM driver, not
       // checked against hardware. Everything else stays pending.
       if (const std::uint32_t *blk = reinterpret_cast<const std::uint32_t *>(kern->crr_process()->get_ptr_on_addr_space(arg2.ptr_address()))) {
           const std::uint32_t reqno = arg1.ptr_address();
           if (reqno == 1) {
               if (std::uint32_t *out = reinterpret_cast<std::uint32_t *>(kern->crr_process()->get_ptr_on_addr_space(blk[0]))) {
                   *out = 1;
               }
               info.complete(epoc::error_none);
           } else if (reqno >= 2 && reqno <= 4) {
               info.complete(epoc::error_none);
           } else if (reqno == 5) {
               // Frame request: stays pending, completed by the frame timer with up to three 160x120 YUYV frames.
               if (!frame_chunk_) {
                   frame_proc_ = kern->crr_process();
                   frame_chunk_ = kern->create<kernel::chunk>(kern->get_memory_system(), frame_proc_, "CamFrames",
                       0, 0x20000, 0x20000, prot_read_write, kernel::chunk_type::normal,
                       kernel::chunk_access::local, kernel::chunk_attrib::none);
               }
               for (int k = 0; k < 3; k++) {
                   desc_addrs_[k] = blk[k + 1];
               }
               start_host_camera();
               pending_info_ = info;
               frame_pending_ = true;
               timing_->schedule_event(OLD_CAMERA_FRAME_INTERVAL_US, frame_evt_, 0);
           } else {
               LOG_TRACE(LDD_MMCIF, "Unimplemented old camera request {} arg2 0x{:x}", reqno, arg2.ptr_address());
           }
       }

       return 0;
   }
}