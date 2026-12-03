/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/

#include <px4_platform_common/getopt.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/time.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/offboard_control_mode.h>
#include <uORB/topics/terminal_guidance_command.h>
#include <uORB/topics/terminal_guidance_status.h>
#include <uORB/topics/vehicle_attitude_setpoint.h>

#include <cstring>

using namespace time_literals;

class DytTgSim final : public ModuleBase<DytTgSim>, public px4::ScheduledWorkItem
{
public:
	enum class Scenario : uint8_t {
		Striking,
		Failed,
		StartTimeout,
		StatusTimeout,
	};

	explicit DytTgSim(Scenario scenario) :
		ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::test1),
		_scenario(scenario)
	{
	}

	~DytTgSim() override { ScheduleClear(); }

	static int task_spawn(int argc, char *argv[])
	{
		Scenario scenario = Scenario::Striking;
		int option_index = 1;
		int option = 0;
		const char *option_arg = nullptr;

		while ((option = px4_getopt(argc, argv, "m:", &option_index, &option_arg)) != EOF) {
			if (option != 'm' || !parse_scenario(option_arg, scenario)) {
				return print_usage("scenario 必须为 striking、failed、start_timeout 或 status_timeout");
			}
		}

		auto *instance = new DytTgSim(scenario);

		if (instance == nullptr) {
			PX4_ERR("创建末制导模拟模块失败");
			return PX4_ERROR;
		}

		_object.store(instance);
		_task_id = task_id_is_work_queue;
		instance->_started_at = hrt_absolute_time();
		instance->ScheduleOnInterval(10_ms);
		PX4_INFO("末制导模拟启动：scenario=%s", scenario_name(scenario));
		return PX4_OK;
	}

	static int custom_command(int argc, char *argv[])
	{
		return print_usage("不支持该命令");
	}

	static int print_usage(const char *reason = nullptr)
	{
		if (reason != nullptr) {
			PX4_WARN("%s", reason);
		}

		PRINT_MODULE_DESCRIPTION("SITL 末制导状态和控制权交班模拟模块。");
		PRINT_MODULE_USAGE_NAME("dyt_tg_sim", "simulation");
		PRINT_MODULE_USAGE_COMMAND("start");
		PRINT_MODULE_USAGE_PARAM_STRING('m', "striking", "striking|failed|start_timeout|status_timeout",
						"模拟场景", true);
		PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
		return PX4_OK;
	}

	int print_status() override
	{
		PX4_INFO("scenario=%s ready=%s ready_msg=0x%02x state=%s status_suspended=%s",
			 scenario_name(_scenario), ready() ? "true" : "false", static_cast<unsigned>(ready_msg()),
			 state_name(_state),
			 _status_suspended ? "true" : "false");
		return PX4_OK;
	}

private:
	static bool parse_scenario(const char *value, Scenario &scenario)
	{
		if (strcmp(value, "striking") == 0) {
			scenario = Scenario::Striking;
		} else if (strcmp(value, "failed") == 0) {
			scenario = Scenario::Failed;
		} else if (strcmp(value, "start_timeout") == 0) {
			scenario = Scenario::StartTimeout;
		} else if (strcmp(value, "status_timeout") == 0) {
			scenario = Scenario::StatusTimeout;
		} else {
			return false;
		}

		return true;
	}

	static const char *scenario_name(Scenario scenario)
	{
		switch (scenario) {
		case Scenario::Striking: return "striking";
		case Scenario::Failed: return "failed";
		case Scenario::StartTimeout: return "start_timeout";
		case Scenario::StatusTimeout: return "status_timeout";
		}

		return "unknown";
	}

	static const char *state_name(uint8_t state)
	{
		switch (state) {
		case terminal_guidance_status_s::STATE_NOT_STARTED: return "NotStarted";
		case terminal_guidance_status_s::STATE_STRIKING: return "Striking";
		case terminal_guidance_status_s::STATE_FAILED: return "Failed";
		default: return "Unknown";
		}
	}

	bool ready() const
	{
		return _state == terminal_guidance_status_s::STATE_NOT_STARTED
		       && hrt_elapsed_time(&_started_at) >= 500_ms
		       && (!_start_requested || _scenario == Scenario::StartTimeout);
	}

	uint8_t ready_msg() const
	{
		uint8_t value = terminal_guidance_status_s::READY_MSG_TARGET_RECOGNIZED
				| terminal_guidance_status_s::READY_MSG_ARMED
				| terminal_guidance_status_s::READY_MSG_RC_STRIKE_SWITCH_READY;

		if (hrt_elapsed_time(&_started_at) >= 500_ms) {
			value |= terminal_guidance_status_s::READY_MSG_HEIGHT_READY;
		}

		return value;
	}

	void set_state(uint8_t state, hrt_abstime now)
	{
		if (_state == state) {
			return;
		}

		_state = state;
		_state_since = now;
		PX4_INFO("末制导模拟状态变化：state=%s", state_name(state));
	}

	void handle_command(const terminal_guidance_command_s &command, hrt_abstime now)
	{
		if (command.desired_state == terminal_guidance_command_s::DESIRED_STATE_STOP) {
			if (_last_command != command.desired_state) {
				PX4_INFO("末制导模拟执行 Stop");
			}

			_last_command = command.desired_state;
			_start_requested = false;
			_start_cycles = 0;
			_status_suspended = false;
			_missing_setpoint_warned = false;
			set_state(terminal_guidance_status_s::STATE_NOT_STARTED, now);
			return;
		}

		if (command.desired_state != terminal_guidance_command_s::DESIRED_STATE_START || _start_requested
		    || _state != terminal_guidance_status_s::STATE_NOT_STARTED) {
			return;
		}

		if (!ready()) {
			return;
		}

		if (!_handover_setpoint_valid) {
			if (!_missing_setpoint_warned) {
				PX4_WARN("末制导模拟拒绝 Start：尚未收到 vehicle_attitude_setpoint");
				_missing_setpoint_warned = true;
			}

			return;
		}

		_last_command = command.desired_state;
		_start_requested = true;
		_start_cycles = 0;
		PX4_INFO("末制导模拟执行 Start：scenario=%s", scenario_name(_scenario));
	}

	void publish_setpoint(hrt_abstime now)
	{
		offboard_control_mode_s mode{};
		mode.timestamp = now;
		mode.attitude = true;
		_offboard_control_mode_pub.publish(mode);

		_handover_setpoint.timestamp = now;
		_attitude_setpoint_pub.publish(_handover_setpoint);
	}

	void publish_status(hrt_abstime now)
	{
		if (_status_suspended) {
			return;
		}

		const bool current_ready = ready();
		const uint8_t current_ready_msg = ready_msg();

		if (!_ready_logged || current_ready != _last_ready || current_ready_msg != _last_ready_msg) {
			PX4_INFO("末制导模拟条件变化：ready=%s ready_msg=0x%02x", current_ready ? "true" : "false",
				 static_cast<unsigned>(current_ready_msg));
			_last_ready = current_ready;
			_last_ready_msg = current_ready_msg;
			_ready_logged = true;
		}

		terminal_guidance_status_s status{};
		status.timestamp = now;
		status.ready = current_ready;
		status.ready_msg = current_ready_msg;
		status.state = _state;
		_status_pub.publish(status);
	}

	void Run() override
	{
		if (should_exit()) {
			ScheduleClear();
			exit_and_cleanup();
			return;
		}

		const hrt_abstime now = hrt_absolute_time();

		if (_state == terminal_guidance_status_s::STATE_NOT_STARTED && !_start_requested) {
			vehicle_attitude_setpoint_s setpoint{};

			if (_attitude_setpoint_sub.update(&setpoint)) {
				_handover_setpoint = setpoint;
				_handover_setpoint_valid = true;
			}
		}

		terminal_guidance_command_s command{};

		if (_command_sub.update(&command)) {
			handle_command(command, now);
		}

		if (_start_requested && _state == terminal_guidance_status_s::STATE_NOT_STARTED
		    && _scenario != Scenario::StartTimeout) {
			if (++_start_cycles >= 2) {
				set_state(terminal_guidance_status_s::STATE_STRIKING, now);
			}
		}

		if (_state == terminal_guidance_status_s::STATE_STRIKING) {
			publish_setpoint(now);

			if (_scenario == Scenario::StatusTimeout && hrt_elapsed_time(&_state_since) >= 100_ms) {
				if (!_status_suspended) {
					PX4_WARN("末制导模拟停止状态发布：用于验证状态更新超时");
					_status_suspended = true;
				}

			} else if (_scenario == Scenario::Failed && hrt_elapsed_time(&_state_since) >= 1_s) {
				set_state(terminal_guidance_status_s::STATE_FAILED, now);
			}
		}

		publish_status(now);
	}

	const Scenario _scenario;
	uORB::Subscription _command_sub{ORB_ID(terminal_guidance_command)};
	uORB::Subscription _attitude_setpoint_sub{ORB_ID(vehicle_attitude_setpoint)};
	uORB::Publication<terminal_guidance_status_s> _status_pub{ORB_ID(terminal_guidance_status)};
	uORB::Publication<offboard_control_mode_s> _offboard_control_mode_pub{ORB_ID(offboard_control_mode)};
	uORB::Publication<vehicle_attitude_setpoint_s> _attitude_setpoint_pub{ORB_ID(vehicle_attitude_setpoint)};

	hrt_abstime _started_at{0};
	hrt_abstime _state_since{0};
	vehicle_attitude_setpoint_s _handover_setpoint{};
	uint8_t _state{terminal_guidance_status_s::STATE_NOT_STARTED};
	uint8_t _last_command{UINT8_MAX};
	uint8_t _start_cycles{0};
	bool _start_requested{false};
	bool _status_suspended{false};
	bool _handover_setpoint_valid{false};
	bool _missing_setpoint_warned{false};
	bool _ready_logged{false};
	bool _last_ready{false};
	uint8_t _last_ready_msg{0};
};

extern "C" __EXPORT int dyt_tg_sim_main(int argc, char *argv[])
{
	return DytTgSim::main(argc, argv);
}
