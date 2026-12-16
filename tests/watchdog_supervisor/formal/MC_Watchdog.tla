----------------------------- MODULE MC_Watchdog -----------------------------
EXTENDS WatchdogSupervisor

\* Exact-ratio scaled constants (1 model tick = 5 ms, supervisor = 1 tick):
\* MCPWM 10 ms -> 2, TIMEOUT 20 ms -> 4, CANBUS 25 ms -> 5,
\* Fast IWDG 12-33 ms -> 3..7, Slow IWDG -> 20, MaxFlash -> 12 (60 ms).
ScaledChannels == {"MCPWM", "CANBUS", "TIMEOUT"}
ScaledChannelsNoCan == {"MCPWM", "TIMEOUT"}

ScaledDeadline ==
    [c \in ScaledChannels |->
        CASE c = "MCPWM" -> 2
          [] c = "CANBUS" -> 5
          [] OTHER -> 4]

ScaledFeedPeriod ==
    [c \in ScaledChannels |->
        CASE c = "MCPWM" -> 1
          [] c = "CANBUS" -> 3
          [] OTHER -> 2]

ScaledDeadlineNoCan ==
    [c \in ScaledChannelsNoCan |->
        CASE c = "MCPWM" -> 2
          [] OTHER -> 4]

ScaledFeedPeriodNoCan ==
    [c \in ScaledChannelsNoCan |->
        CASE c = "MCPWM" -> 1
          [] OTHER -> 2]

\* Exact 1 ms constants matching timeout.c lines 32-35 & 194-213:
ExactDeadline ==
    [c \in ScaledChannels |->
        CASE c = "MCPWM" -> 10
          [] c = "CANBUS" -> 25
          [] OTHER -> 20]

\* Normal healthy periods: MCPWM <= 1 ms, CANBUS <= 11 ms (phase-slip), TIMEOUT <= 10 ms.
ExactFeedPeriod ==
    [c \in ScaledChannels |->
        CASE c = "MCPWM" -> 1
          [] c = "CANBUS" -> 11
          [] OTHER -> 10]

=============================================================================
