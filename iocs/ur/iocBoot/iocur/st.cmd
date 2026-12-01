# ../../bin/${EPICS_HOST_ARCH}/ur st.cmd
< envPaths

dbLoadDatabase("../../dbd/iocurLinux.dbd")
iocurLinux_registerRecordDeviceDriver(pdbbase)

epicsEnvSet("IOCSH_PS1", "$(IOC)>")
epicsEnvSet("PREFIX", "ur:")

# UR robot support
iocshLoad("urRobot.iocsh", "IP=164.54.104.7")

# Load the adapter for our robot and create a mple instance
LuaMpleAdapterConfig("UR", "ur_adapter.lua", "P=$(PREFIX),MPLE=$(MPLE)")
MpleConfig("UR", "$(PREFIX)mple:", "scene.json")

# Load records for showing joint path preview
luaRunString('\
\
local db = require("db")\
\
db.record("bo", P .. "ShowPathPreviewModel")\
\
for i = 1,6 do\
    db.record("ao", string.format("%sPreviewJoint%d", P, i)){\
        PREC = 4\
    }\
end\
', "P=$(PREFIX)")

###############################################################################
iocInit
###############################################################################

# print the time our boot was finished
date
