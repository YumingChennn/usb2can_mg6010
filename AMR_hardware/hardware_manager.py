from unitree_sdk2py.core.channel import ChannelSubscriber, ChannelPublisher
from unitree_sdk2py.core.channel import ChannelFactoryInitialize

from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowCmd_
from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_
from unitree_sdk2py.idl.default import unitree_go_msg_dds__LowState_

from sensor_msgs.msg import JointState

from Motor_Manager_origin_v1 import *

import threading

TOPIC_LOWCMD = "rt/lowcmd"
TOPIC_LOWSTATE = "rt/lowstate"

NUM_MOTOR = 8 

def mujoco_ang2real_ang(dof_pos):
    motor_order = ['frd', 'fld', 'rrd', 'rld',  # Lower legs
                    'fru', 'flu', 'rru', 'rlu',  # Upper legs
                    'frh', 'flh', 'rrh', 'rlh']  # Hips

    mujoco_order = ['frh', 'fru', 'frd', 
                    'flh', 'flu', 'fld',  
                    'rrh', 'rru', 'rrd',
                    'rlh', 'rlu', 'rld']
        
    index_map = [mujoco_order.index(name) for name in motor_order]

    reordered_dof_pos = [dof_pos[i] for i in index_map]

    reordered_dof_pos = [[-reordered_dof_pos[0], reordered_dof_pos[1], -reordered_dof_pos[2], reordered_dof_pos[3]],  
                            [-reordered_dof_pos[4], reordered_dof_pos[5],  -reordered_dof_pos[6], reordered_dof_pos[7]], 
                            [ reordered_dof_pos[8], reordered_dof_pos[9],  -reordered_dof_pos[10], -reordered_dof_pos[11]]]
    
    return reordered_dof_pos

def real_ang2mujoco_ang(dof_pos):
    motor_order = ['frd', 'fld', 'rrd', 'rld',  # Lower legs
                    'fru', 'flu', 'rru', 'rlu',  # Upper legs
                    'frh', 'flh', 'rrh', 'rlh']  # Hips

    mujoco_order = ['frh', 'fru', 'frd', 
                    'flh', 'flu', 'fld',  
                    'rrh', 'rru', 'rrd',
                    'rlh', 'rlu', 'rld']
        
    index_map = [motor_order.index(name) for name in mujoco_order]

    reordered_dof_pos = [dof_pos[i] for i in index_map]

    reordered_dof_pos = [reordered_dof_pos[0], -reordered_dof_pos[1], -reordered_dof_pos[2], 
                          reordered_dof_pos[3], reordered_dof_pos[4], reordered_dof_pos[5],  
                          -reordered_dof_pos[6], -reordered_dof_pos[7], -reordered_dof_pos[8], 
                        -reordered_dof_pos[9],  reordered_dof_pos[10], reordered_dof_pos[11]]
    
    return reordered_dof_pos

class DDSHandler:
    def __init__(self, config_path = "config/motor_config.yaml"):
        ChannelFactoryInitialize(1, "lo")
        self.motor_manager = MotorManager(config_path)
        self.motor_manager.control_cmd.enable_motor()
        self.motor_manager.control_cmd.reset()
        self.motor_manager.run()

        self.pub = None
        self.low_state = None

        
        self.low_state_puber = ChannelPublisher("rt/lowstate", LowState_)
        self.low_state_puber.Init()  
        self.low_state_threading = threading.Thread(target=self.PublishLowState)
        self.low_state_threading.start()
        self.low_state = unitree_go_msg_dds__LowState_()


        self.sub = ChannelSubscriber("rt/lowcmd", LowCmd_)
        self.sub.Init(self.LowCmdMessageHandler, 10)

        self.joint_state_msg = JointState()
        self.last_joint_state_msg = JointState()
        self.joint_state_msg.name = [
            'FL_motor', 'FR_motor', 'RR_motor', 'RL_motor'
        ]

        self.dof_pos = []
        self.dof_vel = []
        self.kp_list = []
        self.kd_list = []

    def LowCmdMessageHandler(self, msg: LowCmd_):
        self.low_cmd = msg
        if self.low_cmd is not None:
            # print(self.low_cmd.motor_cmd)
            dof_pos = []
            dof_vel = []
            kp_list = []
            kd_list = []

            i = 0
            for motor_cmd in self.low_cmd.motor_cmd:
                if i >= NUM_MOTOR:
                    break
                # 
                dof_pos.append(motor_cmd.q)
                dof_vel.append(motor_cmd.dq)
                kp_list.append(motor_cmd.kp)
                kd_list.append(motor_cmd.kd)
                i += 1

                self.dof_pos = dof_pos
                self.dof_vel = dof_vel
                self.kp_list = kp_list
                self.kd_list = kd_list

            self.motor_manager.joint_angles = self.dof_pos[:4]
            self.motor_manager.kp_list = self.kp_list[:4]
            self.motor_manager.kd_list = self.kd_list[:4]


            # print("[LowCmd] dof_pos:", self.dof_pos)
            print("[LowCmd] dof_vel:", self.dof_vel)
            print("[LowCmd] kp:", self.kp_list)
            print("[LowCmd] kd:", self.kd_list)

            time.sleep(0.005)

                    
    def PublishLowState(self):
        while True:
            joint_dof_pos = [0.0] * 12
            if joint_dof_pos is None:
                joint_dof_pos = [0.0] * 12
            
            joint_dof_vel = [0.0] * 12
            if joint_dof_vel is None:
                joint_dof_vel = [0.0] * 12

            low_state = unitree_go_msg_dds__LowState_()
            # IMU

            low_state.head[0] = 0x00
            low_state.head[1] = 0x00
            low_state.level_flag = 0x00
            low_state.imu_state.quaternion    = [0.0, 0.0, 0.0, 0.0]
            low_state.imu_state.gyroscope     = [0.0, 0.0, 0.0]
            low_state.imu_state.accelerometer = [0.0, 0.0, 0.0]

            for i in range(NUM_MOTOR):
                low_state.motor_state[i].q  = float(joint_dof_pos[i])
                low_state.motor_state[i].dq = float(joint_dof_vel[i])
                low_state.motor_state[i].tau_est = 0.0

            self.low_state_puber.Write(low_state)
            time.sleep(1/500)

    def run(self):
        self.is_running = True
        self.run_thread = threading.Thread(target=self.PublishLowState, daemon=True)
        self.run_thread.start()  
    

def main():
    hardware_manager = DDSHandler()
    hardware_manager.run()

if __name__ == '__main__':
    main()