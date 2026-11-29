// Copyright (c) Microsoft Corporation. All rights reserved.
// Licensed under the MIT License.

#ifndef airsim_core_World_hpp
#define airsim_core_World_hpp

#include <atomic>
#include <functional>
#include "common/Common.hpp"
#include "common/UpdatableContainer.hpp"
#include "PhysicsEngineBase.hpp"
#include "PhysicsBody.hpp"
#include "common/common_utils/ScheduledExecutor.hpp"
#include "common/ClockFactory.hpp"

namespace msr
{
namespace airlib
{

    class World : public UpdatableContainer<UpdatableObject*>
    {
    public:
        World(std::unique_ptr<PhysicsEngineBase> physics_engine)
            : physics_engine_(std::move(physics_engine))
        {
            World::clear();
            setName("World");
            physics_engine_->setParent(this);
            if (physics_engine)
                physics_engine_->clear();
        }

        //override updatable interface so we can synchronize physics engine
        //*** Start: UpdatableState implementation ***//
        virtual void resetImplementation() override
        {
            UpdatableContainer::resetImplementation();

            if (physics_engine_)
                physics_engine_->reset();
        }

        virtual void update(float delta = 0) override
        {
            // xsim: hold requested by the user. Nothing advances, including the simulation clock.
            // The lockstep code pauses and resumes the executor on every step, so a user pause
            // cannot live there; it is checked here instead.
            if (held_)
                return;

            ClockFactory::get()->step();
            if (run_until_ > 0 && ClockFactory::get()->nowNanos() >= run_until_) {
                run_until_ = 0;
                held_ = true;
            }

            //first update our objects
            UpdatableContainer::update(delta);

            //now update kinematics state
            if (physics_engine_)
                physics_engine_->update(delta);
        }

        virtual void reportState(StateReporter& reporter) override
        {
            reporter.writeValue("Sleep", 1.0f / executor_.getSleepTimeAvg());
            if (physics_engine_)
                physics_engine_->reportState(reporter);

            //call base
            UpdatableContainer::reportState(reporter);
        }
        //*** End: UpdatableState implementation ***//

        //override membership modification methods so we can synchronize physics engine
        virtual void clear() override
        {
            if (physics_engine_)
                physics_engine_->clear();
            UpdatableContainer::clear();
        }

        virtual void insert(UpdatableObject* member) override
        {
            if (physics_engine_ && member->getPhysicsBody() != nullptr)
                physics_engine_->insert(static_cast<PhysicsBody*>(member->getPhysicsBody()));

            UpdatableContainer::insert(member);
        }

        virtual void erase_remove(UpdatableObject* member) override
        {
            if (physics_engine_ && member->getPhysicsBody() != nullptr)
                physics_engine_->erase_remove(static_cast<PhysicsBody*>(
                    member->getPhysicsBody()));

            UpdatableContainer::erase_remove(member);
        }

        //async updater thread
        void startAsyncUpdator(uint64_t period)
        {
            //TODO: probably we shouldn't be passing around fixed period
            base_period_ = period;
            executor_.initialize(std::bind(&World::worldUpdatorAsync, this, std::placeholders::_1), period);
            executor_.start();
        }
        void stopAsyncUpdator()
        {
            executor_.stop();
        }
        void lock()
        {
            executor_.lock();
        }
        void unlock()
        {
            executor_.unlock();
        }

        virtual ~World()
        {
            executor_.stop();
        }

        void pause(bool is_paused)
        {
            executor_.pause(is_paused);
        }

        bool isPaused() const
        {
            return executor_.isPaused();
        }

        void pauseForTime(double seconds)
        {
            executor_.pauseForTime(seconds);
        }

        // xsim: hold / release the whole simulation (works together with PX4 lockstep).
        void hold(bool is_held)
        {
            run_until_ = 0;
            held_ = is_held;
        }

        bool isHeld() const
        {
            return held_;
        }

        // xsim: simulation speed relative to the configured one, changeable while running.
        // Same policy as the ClockSpeed setting of the multirotor mode: to go faster the loop runs
        // more often with the same step (a larger step makes the vehicle unstable), to go slower
        // the step shrinks.
        bool setSpeed(double speed)
        {
            ClockBase* clock = ClockFactory::get();
            if (speed <= 0 || base_period_ == 0 || clock->getStepSize() <= 0)
                return false;
            if (base_step_ == 0)
                base_step_ = clock->getStepSize();
            if (speed >= 1) {
                clock->setStepSize(base_step_);
                executor_.setPeriod(static_cast<uint64_t>(base_period_ / speed));
            }
            else {
                clock->setStepSize(static_cast<TTimeDelta>(base_step_ * speed));
                executor_.setPeriod(base_period_);
            }
            speed_ = speed;
            return true;
        }

        double getSpeed() const
        {
            return speed_;
        }

        // xsim: run for the given simulation time, then hold again. Does not block.
        void runFor(double seconds)
        {
            run_until_ = ClockFactory::get()->nowNanos() + static_cast<TTimePoint>(seconds * 1E9);
            held_ = false;
        }

        void continueForTime(double seconds)
        {
            executor_.continueForTime(seconds);
        }

        void continueForFrames(uint32_t frames)
        {
            executor_.continueForFrames(frames);
        }

        void setFrameNumber(uint32_t frameNumber)
        {
            executor_.setFrameNumber(frameNumber);
        }

    private:
        bool worldUpdatorAsync(uint64_t dt_nanos)
        {
            unused(dt_nanos);

            try {
                update();
            }
            catch (const std::exception& ex) {
                //Utils::DebugBreak();
                Utils::log(Utils::stringf("Exception occurred while updating world: %s", ex.what()), Utils::kLogLevelError);
            }
            catch (...) {
                //Utils::DebugBreak();
                Utils::log("Exception occurred while updating world", Utils::kLogLevelError);
            }

            return true;
        }

    private:
        std::unique_ptr<PhysicsEngineBase> physics_engine_ = nullptr;
        common_utils::ScheduledExecutor executor_;
        std::atomic_bool held_{ false };
        uint64_t base_period_ = 0;
        TTimeDelta base_step_ = 0;
        std::atomic<double> speed_{ 1.0 };
        std::atomic<TTimePoint> run_until_{ 0 };
    };
}
} //namespace
#endif
