import time
import os
import sys
import gene_sdk_module as gene



K10 = {
		'rax': [0.0, 0.0, -90.0, 0.0, 0.0, 0.0, 0.0], 
		'eax': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
		}
K20 = {
    'rax': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 
    'eax': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    }

v2000 = {
    'tcpMS': 2000.0, 
    'oriRadS': 500.0, 
    'extMS': 2000.0, 
    'extRadS': 500.0
    }

ret = gene.GetAPIBuildDate()
print("\nGetAPIBuildDate ret =\n",ret)

robot_ip = "192.168.88.126"
handle = gene.ConnectRobotController(robot_ip)    
#handle = robot_ip

if handle is None:
    print("handle is none")
    exit()

#左臂6关节角度
ret = gene.TeachJointTarget(handle,"R_DL6")
print("\nTeachJointTarget R_DL6 = ",ret)

#右臂6关节角度
ret = gene.TeachJointTarget(handle,"R_DR6")
print("\nTeachJointTarget R_DR6 = ",ret)


# exit()

ret = gene.SetOperManual(handle)
print("\nSetOperManual ret =",ret)
ret = gene.SetCtrlEnable(handle)
print("\nSetCtrlEnable ret =",ret)

ret = gene.GetMotorSpeed(handle,"R_DL6")
print("\nGetMotorSpeed ret =",ret)

ret = gene.GetMotorTorque(handle,"R_DL6")
print("\nGetMotorTorque ret =",ret)


ret = gene.MC_Init(handle)
print("\nMC_Init ret =",ret)
ret = gene.MC_Start(handle)
print("\nMC_Start ret =",ret)

print("\GetCtrlState  =", gene.GetCtrlState(handle) )
time.sleep(1)

ret = gene.MC_MoveAbsJ(handle,K10,v2000,0)
print("\nMC_MoveAbsJ v2000 mg1 ret =",ret)
# gene.MC_WaitEndOfMotion(handle,100)

ret = gene.MC_MoveAbsJ(handle,K10,v2000,1)
print("\nMC_MoveAbsJ None mg1 ret =",ret)
# gene.MC_WaitEndOfMotion(handle,100)

# ret = gene.MC_MoveAbsJ(handle,K20,v2000,0)
# gene.MC_WaitEndOfMotion(handle,100)

# ret = gene.MC_MoveAbsJ(handle,K20,v2000,1)
# gene.MC_WaitEndOfMotion(handle,100)


