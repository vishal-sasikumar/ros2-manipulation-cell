# What the cell is doing right now, for the operator panel.
uint8 IDLE=0
uint8 RUNNING=1
uint8 HOMING=2
uint8 STOPPED=3  # A job was canceled or failed. A person should look.

uint8 state
uint32 cycle          # Number of the current cycle, starting at 1
uint32 cycles         # Cycles in the job list
uint32 succeeded      # Successful cycles in this run
string object_id
string phase
bool may_hold_part    # The gripper may still hold a part
string message
