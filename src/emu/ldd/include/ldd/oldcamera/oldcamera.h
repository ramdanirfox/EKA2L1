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

#pragma once

#include <kernel/ldd.h>
#include <utils/reqsts.h>

#include <memory>

namespace eka2l1 {
    class ntimer;
    namespace kernel {
        class chunk;
    }
    namespace drivers::camera {
        class instance;
    }
}

namespace eka2l1::ldd {
   class old_camera_channel : public channel {
   public:
       // EXPERIMENT state: paced test-pattern frames
       ntimer *timing_ = nullptr;
       int frame_evt_ = -1;
       epoc::notify_info pending_info_;
       bool frame_pending_ = false;
       std::uint32_t desc_addrs_[3] = { 0, 0, 0 };
       kernel::process *frame_proc_ = nullptr;
       kernel::chunk *frame_chunk_ = nullptr;
       std::uint32_t frame_counter_ = 0;

       // Host camera (drivers/camera backends). Frames arrive on the backend's thread, are converted to YUYV there
       // and picked up by the frame timer on the emulator thread, so the backend never touches the kernel.
       struct host_feed;
       std::shared_ptr<host_feed> feed_;
       std::unique_ptr<drivers::camera::instance> host_cam_;
       bool host_tried_ = false;

       void start_host_camera();
       void stop_host_camera();
       void deliver_frame();

       explicit old_camera_channel(kernel_system *kern, system *sys, epoc::version ver);
       ~old_camera_channel() override;

       std::int32_t do_control(kernel::thread *r, const std::uint32_t n, const eka2l1::ptr<void> arg1,
           const eka2l1::ptr<void> arg2) override;

       std::int32_t do_request(epoc::notify_info info, const std::uint32_t n,
           const eka2l1::ptr<void> arg1, const eka2l1::ptr<void> arg2,
           const bool is_supervisor) override;
   };

   /**
    * @brief MMC interface channel factory.
    */
   class old_camera_factory : public factory {
   public:
       explicit old_camera_factory(kernel_system *kern, system *sys);

       ~old_camera_factory() override {
       }

       void install() override;
       std::unique_ptr<channel> make_channel(epoc::version ver) override;
   };

   /**
    * @brief Same camera stand-in, for ROMs whose camera server creates the channel as "camdrv" (camldd.ldd).
    */
   class old_camera_drv_factory : public old_camera_factory {
   public:
       using old_camera_factory::old_camera_factory;

       void install() override;
   };
}