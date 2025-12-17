import time
import os
import sys
import gene_sdk_module as gene

wobj0 = {
            'robHold': False, 
            'ufprog': True, 
            'ufmecName': '', 
            'uframe': {'pos': {'x': 0.0, 'y': 0.0, 'z': 0.0}, 'orient': {'u0': 1.0, 'u1': 0.0, 'u2': 0.0, 'u3': 0.0}}, 
            'oframe': {'pos': {'x': 0.0, 'y': 0.0, 'z': 0.0}, 'orient': {'u0': 1.0, 'u1': 0.0, 'u2': 0.0, 'u3': 0.0}}
            }
load0 = {
        "mass":0.0,
        "pose":{'pos': {'x': 0.0, 'y': 0.0, 'z': 0.0}, 'orient': {'u0': 1.0, 'u1': 0.0, 'u2': 0.0, 'u3': 0.0}},
        "centralInertia":[0.0,0.0,0.0,0.0,0.0,0.0]
        }
tool0 = {
        "robHold":True,
        "toolFrame":{'pos': {'x': 0, 'y':0, 'z':0}, 'orient': {'u0': 1, 'u1':0, 'u2': 0, 'u3':0}},
        "load":
        {
        "mass":0.0,
        "pose":{'pos': {'x': 0.0, 'y': 0.0, 'z': 0.0}, 'orient': {'u0': 1.0, 'u1': 0.0, 'u2': 0.0, 'u3': 0.0}},
        "centralInertia":[0.0,0.0,0.0,0.0,0.0,0.0]
        }
        }
fineZone =  {
    'finep': True, 
    'tcpM': 0, 
    'oriTcpM': 0, 
    'extTcpM': 0, 
    'oriRad': 0, 
    'extM': 0, 
    'extRad': 0
}

K10 = {
		'rax': [343.755, -59.461, -41.508, -60.000, 0, 0, 0.0], 
		'eax': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
		}
K20 = {
    'rax': [114.969, 75.952, 49.790, 60.000, 0, 0, 0.0], 
    'eax': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    }
P10 = {
		'pos': {'x': 1200.0, 'y': 0.0, 'z': 400.0}, 
		'orient': {'u0': 0.0002960001293104142, 'u1': -0.4396251440048218, 'u2': -0.8981813192367554, 'u3': 0.0001230000489158556}, 
		'config': {'conf1': 0, 'conf4': 0, 'conf6': 0, 'confx': 0}, 
		'extJoints': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 
		'armAngle': 0.0
		}    
P20 = {
		'pos': {'x': 1300.0, 'y': 0.0, 'z': 400.0}, 
		'orient': {'u0': 0.0002960001293104142, 'u1': -0.4396251440048218, 'u2': -0.8981813192367554, 'u3': 0.0001230000489158556}, 
		'config': {'conf1': 0, 'conf4': 0, 'conf6': 0, 'confx': 0}, 
		'extJoints': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 
		'armAngle': 0.0
		} 
v2000 = {
    'tcpMS': 2000.0, 
    'oriRadS': 500.0, 
    'extMS': 2000.0, 
    'extRadS': 500.0
    }

#ret = gene.GetAPIBuildDate()
#print("\nGetAPIBuildDate ret =\n",ret)

robot_ip = "192.168.88.126"
handle = gene.ConnectRobotController(robot_ip)    
#handle = robot_ip

if handle is None:
    print("handle is none")
    exit()

# ret = gene.TeachJointTarget(handle,"CoScara")
# print("\nTeachJointTarget ret = ",ret)


# exit()

ret = gene.SetOperManual(handle)
print("\nSetOperManual ret =",ret)
ret = gene.SetCtrlEnable(handle)
print("\nSetCtrlEnable ret =",ret)

ret = gene.GetMotorSpeed(handle,"ROB_1")
print("\nGetMotorSpeed ret =",ret)

ret = gene.GetMotorTorque(handle,"ROB_1")
print("\nGetMotorTorque ret =",ret)


ret = gene.MC_Init(handle)
print("\nMC_Init ret =",ret)
ret = gene.MC_Start(handle)
print("\nMC_Start ret =",ret)

ret = gene.MC_PathAccLim(handle,1,50,1,30)
print("\nMC_PathAccLim ret =",ret)

ret = gene.MC_SetWobj(handle,wobj0)
print("\nMC_SetWobj ret =",ret)

ret = gene.MC_SetWobj(handle,wobj0,1);
print("\nMC_SetWobj 1 ret =",ret)

ret = gene.MC_SetTool(handle,tool0)
print("\nMC_SetTool ret =",ret)

ret = gene.MC_SetTool(handle,tool0,1)
print("\nMC_SetTool 1 ret =",ret)

ret = gene.MC_SetLoad(handle,load0)
print("\nMC_SetLoad ret =",ret)

ret = gene.MC_SetLoad(handle,load0,1)
print("\nMC_SetLoad 1 ret =",ret)

ret = gene.MC_SetZone(handle,fineZone)
print("\nMC_SetZone ret =",ret)

ret = gene.MC_SetZone(handle,fineZone,1)
print("\nMC_SetZone 1 ret =",ret)

ret = gene.MC_SetSpeed(handle,v2000)
print("\nMC_SetZone ret =",ret)

ret = gene.MC_SetSpeed(handle,v2000,1)
print("\nMC_SetZone 1 ret =",ret)

ret = gene.MC_MoveAbsJ(handle,K10)
print("\nMC_MoveAbsJ  ret =",ret)

ret = gene.MC_MoveAbsJ(handle,K10,v2000)
print("\nMC_MoveAbsJ v2000 ret =",ret)

ret = gene.MC_MoveAbsJ(handle,K10,v2000,1)
print("\nMC_MoveAbsJ v2000 mg1 ret =",ret)

ret = gene.MC_MoveAbsJ(handle,K20,None,2)
print("\nMC_MoveAbsJ None mg1 ret =",ret)

ret = gene.MC_MoveL(handle,P10)
print("\nMC_MoveL  ret =",ret)

ret = gene.MC_MoveL(handle,P10,v2000)
print("\nMC_MoveL v2000 ret =",ret)

ret = gene.MC_MoveL(handle,P10,v2000,1)
print("\nMC_MoveL v2000 mg1 ret =",ret)

ret = gene.MC_MoveL(handle,P10,None,2)
print("\nMC_MoveL None mg1 ret =",ret)

ret = gene.MC_MoveJ(handle,P10)
print("\nMC_MoveJ  ret =",ret)

ret = gene.MC_MoveJ(handle,P10,v2000)
print("\nMC_MoveL v2000 ret =",ret)

ret = gene.MC_MoveJ(handle,P10,v2000,1)
print("\nMC_MoveJ v2000 mg1 ret =",ret)

ret = gene.MC_MoveJ(handle,P10,None,2)
print("\nMC_MoveL None mg1 ret =",ret)

ret = gene.MC_MoveC(handle,P10,P20)
print("\nMC_MoveC  ret =",ret)

ret = gene.MC_MoveC(handle,P10,P20,v2000)
print("\nMC_MoveC v2000 ret =",ret)

ret = gene.MC_MoveC(handle,P10,P20,v2000,1)
print("\nMC_MoveC v2000 mg1 ret =",ret)

ret = gene.MC_MoveC(handle,P10,P20,None,2)
print("\nMC_MoveC None mg2 ret =",ret)

ret = gene.MC_ConfJ(handle,0)
print("\nMC_ConfJ ret =",ret)

ret = gene.MC_ConfJ(handle,1)
print("\nMC_ConfJ ret =",ret)

ret = gene.MC_ConfL(handle,0)
print("\nMC_ConfL ret =",ret)

ret = gene.MC_ConfL(handle,1)
print("\nMC_ConfL ret =",ret)

ret = gene.MC_Sleep(handle,100)
print("\nMC_Sleep ret =",ret)

ret = gene.GJAW_Open(handle)

time.sleep(10)
