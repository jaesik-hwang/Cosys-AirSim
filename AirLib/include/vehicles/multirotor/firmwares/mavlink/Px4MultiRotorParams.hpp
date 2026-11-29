// Copyright (c) Microsoft Corporation. All rights reserved.
// Licensed under the MIT License.

#ifndef msr_airlib_vehicles_Px4MultiRotor_hpp
#define msr_airlib_vehicles_Px4MultiRotor_hpp

#include <cstdlib>
#include <fstream>
#include <map>
#include <stdexcept>
#include <string>
#include "vehicles/multirotor/firmwares/mavlink/MavLinkMultirotorApi.hpp"
#include "common/AirSimSettings.hpp"
#include "sensors/SensorFactory.hpp"
#include "vehicles/multirotor/MultiRotorParams.hpp"

namespace msr
{
namespace airlib
{

    class Px4MultiRotorParams : public MultiRotorParams
    {
    public:
        Px4MultiRotorParams(const AirSimSettings::MavLinkVehicleSetting& vehicle_setting, std::shared_ptr<const SensorFactory> sensor_factory)
            : sensor_factory_(sensor_factory)
        {
            connection_info_ = getConnectionInfo(vehicle_setting);
        }

        virtual ~Px4MultiRotorParams() = default;

        virtual std::unique_ptr<MultirotorApiBase> createMultirotorApi() override
        {
            unique_ptr<MultirotorApiBase> api(new MavLinkMultirotorApi());
            auto api_ptr = static_cast<MavLinkMultirotorApi*>(api.get());
            api_ptr->initialize(connection_info_, &getSensors(), true);

            return api;
        }

        virtual void setupParams() override
        {
            auto& params = getParams();

            if (connection_info_.model == "Blacksheep") {
                setupFrameBlacksheep(params);
            }
            else if (connection_info_.model == "Flamewheel") {
                setupFrameFlamewheel(params);
            }
            else if (connection_info_.model == "FlamewheelFLA") {
                setupFrameFlamewheelFLA(params);
            }
            else if (connection_info_.model == "Hexacopter") {
                setupFrameGenericHex(params);
            }
            else if (connection_info_.model == "Octocopter") {
                setupFrameGenericOcto(params);
            }
            else if (connection_info_.model == "XsimCustom") {
                setupFrameXsimCustom(params);
            }
            else //Generic
                setupFrameGenericQuad(params);
        }

    protected:
        virtual const SensorFactory* getSensorFactory() const override
        {
            return sensor_factory_.get();
        }

    private:
        // xsim: quad-X frame whose parameters come from a text file ("name value" per line) given by the
        // environment variable XSIM_VEHICLE_PARAMS. Missing names keep the defaults below.
        void setupFrameXsimCustom(Params& params)
        {
            std::map<std::string, real_T> v = {
                { "mass", 1.0f }, { "arm_length", 0.2275f }, { "rotor_z", 0.025f }, { "motor_assembly_weight", 0.055f },
                { "body_box_x", 0.180f }, { "body_box_y", 0.11f }, { "body_box_z", 0.040f },
                { "max_rpm", 6396.667f }, { "propeller_diameter", 0.2286f }, { "propeller_height", 0.01f },
                { "C_T", 0.109919f }, { "C_P", 0.040164f },
                { "linear_drag_coefficient", 1.3f / 4.0f }, { "angular_drag_coefficient", 1.3f / 4.0f },
                { "inertia_xx", -1.0f }, { "inertia_yy", -1.0f }, { "inertia_zz", -1.0f }
            };
            const char* path = std::getenv("XSIM_VEHICLE_PARAMS");
            if (path == nullptr)
                throw std::invalid_argument("Model XsimCustom needs the environment variable XSIM_VEHICLE_PARAMS");
            std::ifstream file(path);
            if (!file.is_open())
                throw std::invalid_argument(std::string("cannot open vehicle parameter file ") + path);
            std::string name;
            real_T value;
            while (file >> name >> value)
                v[name] = value;

            params.rotor_count = 4;
            std::vector<real_T> arm_lengths(params.rotor_count, v["arm_length"]);
            params.mass = v["mass"];
            const real_T motor_assembly_weight = v["motor_assembly_weight"];
            const real_T box_mass = params.mass - params.rotor_count * motor_assembly_weight;

            params.rotor_params.max_rpm = v["max_rpm"];
            params.rotor_params.propeller_diameter = v["propeller_diameter"];
            params.rotor_params.propeller_height = v["propeller_height"];
            params.rotor_params.C_T = v["C_T"];
            params.rotor_params.C_P = v["C_P"];
            params.rotor_params.calculateMaxThrust();

            params.linear_drag_coefficient = v["linear_drag_coefficient"];
            params.angular_drag_coefficient = v["angular_drag_coefficient"];

            params.body_box.x() = v["body_box_x"];
            params.body_box.y() = v["body_box_y"];
            params.body_box.z() = v["body_box_z"];

            initializeRotorQuadX(params.rotor_poses, params.rotor_count, arm_lengths.data(), v["rotor_z"]);
            computeInertiaMatrix(params.inertia, params.body_box, params.rotor_poses, box_mass, motor_assembly_weight);
            if (v["inertia_xx"] > 0) params.inertia(0, 0) = v["inertia_xx"];
            if (v["inertia_yy"] > 0) params.inertia(1, 1) = v["inertia_yy"];
            if (v["inertia_zz"] > 0) params.inertia(2, 2) = v["inertia_zz"];
        }

        static const AirSimSettings::MavLinkConnectionInfo& getConnectionInfo(const AirSimSettings::MavLinkVehicleSetting& vehicle_setting)
        {
            return vehicle_setting.connection_info;
        }

    private:
        AirSimSettings::MavLinkConnectionInfo connection_info_;
        std::shared_ptr<const SensorFactory> sensor_factory_;
    };
}
} //namespace
#endif
