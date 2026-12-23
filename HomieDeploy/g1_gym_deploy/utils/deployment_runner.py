import copy
import time
import os

import numpy as np
import torch



class DeploymentRunner:
    # Policy handoff after every calibrate(): the policy's delta (0.25 * action) is blended in
    # over HANDOFF_BLEND_STEPS policy steps (5 = 0.1 s at 50 Hz). See run().
    HANDOFF_BLEND_STEPS = 5

    def __init__(self, experiment_name="unnamed", se=None):
        self.agents = {}
        self.policy = None
        self.command_profile = None
        self.se = se

        self.control_agent_name = None
        self.command_agent_name = None



    def add_open_loop_agent(self, agent, name):
        self.agents[name] = agent
        self.logger.add_robot(name, agent.env.cfg)

    def add_control_agent(self, agent, name):
        self.control_agent_name = name
        self.agents[name] = agent

    def set_command_agents(self, name):
        self.command_agent = name

    def add_policy(self, policy):
        self.policy = policy

    def add_command_profile(self, command_profile):
        self.command_profile = command_profile


    def _hold_until_r2(self, agent, cal_action):
        """Re-send the hold pose at 50 Hz until R2 is pressed.

        g1_control damps all motors if commands stop for 0.3 s, so a wait must keep publishing.
        """
        se = self.command_profile.state_estimator
        hold = torch.from_numpy(cal_action[0:1, :])
        while not se.right_lower_right_switch_pressed:
            agent.env.publish_action(hold)
            time.sleep(0.02)
        se.right_lower_right_switch_pressed = False

    def calibrate(self, wait=True):
        # first, if the robot is not in nominal pose, move slowly to the nominal pose
        for agent_name in self.agents.keys():
            if hasattr(self.agents[agent_name], "get_obs"):
                agent = self.agents[agent_name]
                agent.get_obs()
                joint_pos = agent.dof_pos[:12]
                final_goal = np.array([-0.1000,  0.0000,  0.0000,  0.3000, -0.2000,  0.0000, -0.1000,  0.0000,
                    0.0000,  0.3000, -0.2000,  0.0000], dtype=np.float64)

                print(f"About to calibrate; the robot will stand [Press R2 to calibrate]")
                while wait:
                    if self.command_profile.state_estimator.right_lower_right_switch_pressed:
                        self.command_profile.state_estimator.right_lower_right_switch_pressed = False
                        break
                target = joint_pos
                cal_action = np.zeros((agent.num_envs, agent.num_lower_dofs))
                target_sequence = []
                while np.max(np.abs(target - final_goal)) > 0.01:
                    target -= np.clip((target - final_goal), -0.05, 0.05)
                    target_sequence += [copy.deepcopy(target)]
                for target in target_sequence:
                    next_target = target
                    action_scale = 0.25

                    # target is an absolute joint angle, but step() treats its input like a
                    # policy action: angle = action * 0.25 + default pose. Subtract the default
                    # pose (= final_goal) so it isn't added twice.
                    next_target = (next_target - final_goal) / action_scale
                    cal_action[:, 0:12] = next_target
                    agent.step(torch.from_numpy(cal_action))
                    agent.get_obs()
                    time.sleep(0.05)

                print("Starting pose calibrated [Press R2 to start controller]")
                self._hold_until_r2(agent, cal_action)

                for agent_name in self.agents.keys():
                    obs = self.agents[agent_name].reset()
                    if agent_name == self.control_agent_name:
                        control_obs = obs

        return control_obs


    def run(self, num_log_steps=1000000000, max_steps=100000000):
        assert self.control_agent_name is not None, "cannot deploy, runner has no control agent!"
        # assert self.policy is not None, "cannot deploy, runner has no policy!"
        assert self.command_profile is not None, "cannot deploy, runner has no command profile!"

        # TODO: add basic test for comms

        for agent_name in self.agents.keys():
            obs = self.agents[agent_name].reset()
            if agent_name == self.control_agent_name:
                control_obs = obs
        control_obs = self.calibrate(wait=True)['obs_history']

        # now, run control loop

        # Blend the policy in after every calibrate(), so the leg targets don't jump from the
        # stand pose to the policy's pose in one step: target = stand pose + alpha * 0.25 * action,
        # alpha = 1/(N+1), ..., N/(N+1), then 1, with N = HANDOFF_BLEND_STEPS.
        # MuJoCo: peak leg torque at the handoff 59 -> 27 N*m with N = 5 (0.1 s). Keep it short:
        # the policy needs its full output to balance, and blends of 0.3 s or more let the robot
        # lean back and then spike as hard as no blend.
        handoff_i = 0

        try:
            for i in range(max_steps):

                action = self.policy(control_obs)
                n = self.HANDOFF_BLEND_STEPS
                blend = (handoff_i + 1) / (n + 1) if handoff_i < n else 1.0
                handoff_i += 1
                for agent_name in self.agents.keys():
                    obs = self.agents[agent_name].step(action, blend=blend)

                    if agent_name == self.control_agent_name:
                        control_obs = obs['obs_history']

                # bad orientation emergency stop
                rpy = self.agents[self.control_agent_name].se.get_rpy()
                if abs(rpy[0]) > 1.6 or abs(rpy[1]) > 1.6:
                    control_obs = self.calibrate(wait=False)['obs_history']
                    handoff_i = 0

                if self.command_profile.state_estimator.right_lower_right_switch_pressed:
                    # R2 while running: go back to the stand pose and hold it until R2 is pressed again.
                    # (Holding keeps sending commands, so g1_control's 0.3 s watchdog doesn't trip.)
                    self.command_profile.state_estimator.right_lower_right_switch_pressed = False
                    control_obs = self.calibrate(wait=False)['obs_history']
                    handoff_i = 0

            # finally, return to the nominal pose
            control_obs = self.calibrate(wait=False)

        except KeyboardInterrupt:
            pass
