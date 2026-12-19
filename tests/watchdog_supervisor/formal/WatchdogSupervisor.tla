------------------------- MODULE WatchdogSupervisor -------------------------
(*
 * Formal TLA+ model of the rolling IWDG watchdog supervisor and slow-mode
 * flash-maintenance transitions in timeout.c (PR #21, head d48da55a).
 *
 * State space is finite and shift-invariant (ages clamped at MaxAge, no
 * monotonically growing counters when MaxBurstOps = 0), enabling exhaustive
 * TLC model checking of both safety invariants and temporal liveness.
 *)

EXTENDS Integers, FiniteSets

CONSTANTS
    Channels,               \* e.g. {"MCPWM", "CANBUS", "TIMEOUT"}
    Deadline,               \* [Channels -> Nat]
    FeedPeriod,             \* [Channels -> Nat]
    FastIwdgMin,            \* min fast IWDG timeout in model ticks
    FastIwdgMax,            \* max fast IWDG timeout in model ticks
    SlowIwdgTicks,          \* slow IWDG timeout in model ticks
    MaxFlashTicks,          \* max single flash-maintenance blackout duration
    MaxBurstOps,            \* 0 = unbounded arbitrary bursts; >0 = bound burst count
    AllowWedging,           \* BOOLEAN: allow channel(s) to permanently wedge
    AllowBurstWrites,       \* BOOLEAN: allow repeated slow-mode/restore bursts
    AllowUnpairedSlow,      \* BOOLEAN: allow unpaired slowest() without restore
    AllowSrStuck,           \* BOOLEAN: allow IWDG->SR PVU/RVU stuck fault
    AllowPubPreempt,        \* BOOLEAN: allow preemption inside 2-step wdt_publish
    AllowIsrPreempt,        \* BOOLEAN: allow fast ISR between last load and now read
    TickAdvancesInFlash     \* BOOLEAN: TRUE if systime advances while flash lock held

ASSUME
    /\ Channels # {}
    /\ FastIwdgMin >= 1
    /\ FastIwdgMax >= FastIwdgMin
    /\ SlowIwdgTicks > MaxFlashTicks + 1
    /\ MaxFlashTicks >= 1

Max(a, b) == IF a >= b THEN a ELSE b
Min(a, b) == IF a <= b THEN a ELSE b

\* Clamp ages safely above all deadlines and flash durations.
MaxAge == SlowIwdgTicks + 2

VARIABLES
    wdtSlow,                \* wdt_iwdg_slow
    wdtRecovering,          \* wdt_recovering
    recAge,                 \* now - wdt_recovery_start (clamped)
    chAge,                  \* [Channels -> 0..MaxAge]: now - *wdt_channels[c].ts
    chBaseAge,              \* [Channels -> 0..MaxAge]: now - wdt_recovery_baseline[c]
    chSameAsBase,           \* [Channels -> BOOLEAN]: exact ts[c] == baseline[c]
    pubPending,             \* [Channels -> BOOLEAN]: inside wdt_publish between read & store
    pubValAge,              \* [Channels -> 0..MaxAge]: age of read chVTGetSystemTimeX()
    pubSameAsBase,          \* [Channels -> BOOLEAN]: captured ts == baseline[c]
    feedWait,               \* [Channels -> 0..MaxAge]: elapsed since last feed start
    wedged,                 \* [Channels -> BOOLEAN]: permanently stalled channel
    flashActive,            \* caller holds slow-mode flash blackout
    flashElapsed,           \* ticks elapsed in current flash blackout
    burstCount,             \* bounded only when MaxBurstOps > 0 (or 0..1 if ~AllowBurstWrites)
    supDue,                 \* 0..1 ticks until supervisor's next 1 ms check
    supReading,             \* TRUE if supervisor loaded last and paused before reading now
    supLoadedAge,           \* [Channels -> 0..MaxAge]: sampled (now0 - last)
    supLoadedSameBase,      \* [Channels -> BOOLEAN]: sampled (last == baseline)
    supLoadedRecAge,        \* 0..MaxAge: sampled (now0 - recovery_start)
    supPreemptDelta,        \* ticks elapsed between last load and now read
    iwdgMode,               \* "FAST" or "SLOW"
    iwdgRem,                \* hardware IWDG countdown ticks remaining
    kickedWhileStale,       \* audit flag: TRUE if IWDG reloaded while a channel was stale
    halted,                 \* chSysHalt() called
    iwdgReset               \* hardware IWDG counter hit 0

vars == <<
    wdtSlow, wdtRecovering, recAge, chAge, chBaseAge, chSameAsBase,
    pubPending, pubValAge, pubSameAsBase, feedWait, wedged,
    flashActive, flashElapsed, burstCount, supDue,
    supReading, supLoadedAge, supLoadedSameBase, supLoadedRecAge, supPreemptDelta,
    iwdgMode, iwdgRem, kickedWhileStale, halted, iwdgReset
>>

TypeOK ==
    /\ wdtSlow \in BOOLEAN
    /\ wdtRecovering \in BOOLEAN
    /\ recAge \in 0..MaxAge
    /\ chAge \in [Channels -> 0..MaxAge]
    /\ chBaseAge \in [Channels -> 0..MaxAge]
    /\ chSameAsBase \in [Channels -> BOOLEAN]
    /\ pubPending \in [Channels -> BOOLEAN]
    /\ pubValAge \in [Channels -> 0..MaxAge]
    /\ pubSameAsBase \in [Channels -> BOOLEAN]
    /\ feedWait \in [Channels -> 0..MaxAge]
    /\ wedged \in [Channels -> BOOLEAN]
    /\ flashActive \in BOOLEAN
    /\ flashElapsed \in 0..MaxFlashTicks
    /\ burstCount \in Nat
    /\ supDue \in 0..1
    /\ supReading \in BOOLEAN
    /\ supLoadedAge \in [Channels -> 0..MaxAge]
    /\ supLoadedSameBase \in [Channels -> BOOLEAN]
    /\ supLoadedRecAge \in 0..MaxAge
    /\ supPreemptDelta \in 0..MaxAge
    /\ iwdgMode \in {"FAST", "SLOW"}
    /\ iwdgRem \in 0..SlowIwdgTicks
    /\ kickedWhileStale \in BOOLEAN
    /\ halted \in BOOLEAN
    /\ iwdgReset \in BOOLEAN

SystemAlive == ~halted /\ ~iwdgReset

ChannelEffAge(c) ==
    IF wdtRecovering /\ chSameAsBase[c]
    THEN recAge
    ELSE chAge[c]

AllChannelsHealthy ==
    \A c \in Channels : ChannelEffAge(c) < Deadline[c]

AllChannelsRecovered ==
    \A c \in Channels : ~chSameAsBase[c]

ReloadVal(mode) ==
    IF mode = "FAST"
    THEN {FastIwdgMin, FastIwdgMax}
    ELSE {SlowIwdgTicks}

CanEnterSlow ==
    /\ (AllowBurstWrites \/ burstCount = 0)
    /\ (MaxBurstOps = 0 \/ burstCount < MaxBurstOps)

NextBurstCount ==
    IF MaxBurstOps > 0
    THEN burstCount + 1
    ELSE IF AllowBurstWrites THEN 0 ELSE 1

Init ==
    /\ wdtSlow = FALSE
    /\ wdtRecovering = FALSE
    /\ recAge = 0
    /\ chAge = [c \in Channels |-> 0]
    /\ chBaseAge = [c \in Channels |-> 0]
    /\ chSameAsBase = [c \in Channels |-> FALSE]
    /\ pubPending = [c \in Channels |-> FALSE]
    /\ pubValAge = [c \in Channels |-> 0]
    /\ pubSameAsBase = [c \in Channels |-> FALSE]
    /\ feedWait = [c \in Channels |-> 0]
    /\ wedged = [c \in Channels |-> FALSE]
    /\ flashActive = FALSE
    /\ flashElapsed = 0
    /\ burstCount = 0
    /\ supDue = 1
    /\ supReading = FALSE
    /\ supLoadedAge = [c \in Channels |-> 0]
    /\ supLoadedSameBase = [c \in Channels |-> FALSE]
    /\ supLoadedRecAge = 0
    /\ supPreemptDelta = 0
    /\ iwdgMode = "FAST"
    /\ iwdgRem \in {FastIwdgMin, FastIwdgMax}
    /\ kickedWhileStale = FALSE
    /\ halted = FALSE
    /\ iwdgReset = FALSE

\* Producer channel starts wdt_publish() (or performs atomic publish if ~AllowPubPreempt or ISR MCPWM).
ProducerFeedStart(c) ==
    /\ SystemAlive
    /\ ~flashActive
    /\ ~wedged[c]
    /\ ~pubPending[c]
    \* If supervisor is inside chSysLock, only fast ISR (MCPWM) could preempt when AllowIsrPreempt.
    /\ (~supReading \/ (AllowIsrPreempt /\ c = "MCPWM"))
    /\ IF AllowPubPreempt /\ c # "MCPWM"
       THEN /\ pubPending' = [pubPending EXCEPT ![c] = TRUE]
            /\ pubValAge' = [pubValAge EXCEPT ![c] = 0]
            /\ pubSameAsBase' = [pubSameAsBase EXCEPT ![c] = (wdtRecovering /\ chBaseAge[c] = 0)]
            /\ UNCHANGED <<chAge, chSameAsBase, feedWait>>
       ELSE /\ chAge' = [chAge EXCEPT ![c] = 0]
            /\ chSameAsBase' = [chSameAsBase EXCEPT ![c] = (wdtRecovering /\ chBaseAge[c] = 0)]
            /\ feedWait' = [feedWait EXCEPT ![c] = 0]
            /\ UNCHANGED <<pubPending, pubValAge, pubSameAsBase>>
    /\ UNCHANGED <<wdtSlow, wdtRecovering, recAge, chBaseAge, wedged,
                   flashActive, flashElapsed, burstCount, supDue,
                   supReading, supLoadedAge, supLoadedSameBase, supLoadedRecAge, supPreemptDelta,
                   iwdgMode, iwdgRem, kickedWhileStale, halted, iwdgReset>>

\* Producer completes relaxed store in wdt_publish().
ProducerFeedStore(c) ==
    /\ SystemAlive
    /\ ~flashActive
    /\ AllowPubPreempt
    /\ pubPending[c]
    /\ (~supReading \/ (AllowIsrPreempt /\ c = "MCPWM"))
    /\ chAge' = [chAge EXCEPT ![c] = pubValAge[c]]
    /\ chSameAsBase' = [chSameAsBase EXCEPT ![c] = (wdtRecovering /\ pubSameAsBase[c])]
    /\ pubPending' = [pubPending EXCEPT ![c] = FALSE]
    /\ feedWait' = [feedWait EXCEPT ![c] = 0]
    /\ UNCHANGED <<wdtSlow, wdtRecovering, recAge, chBaseAge,
                   pubValAge, pubSameAsBase, wedged,
                   flashActive, flashElapsed, burstCount, supDue,
                   supReading, supLoadedAge, supLoadedSameBase, supLoadedRecAge, supPreemptDelta,
                   iwdgMode, iwdgRem, kickedWhileStale, halted, iwdgReset>>

\* Permanently wedge a channel (at most one channel at a time keeps state space
\* compact; any multi-channel stall is strictly easier to detect under \A).
WedgeChannel(c) ==
    /\ AllowWedging
    /\ SystemAlive
    /\ \A x \in Channels : ~wedged[x]
    /\ ~supReading
    /\ wedged' = [wedged EXCEPT ![c] = TRUE]
    /\ feedWait' = [feedWait EXCEPT ![c] = 0]
    /\ UNCHANGED <<wdtSlow, wdtRecovering, recAge, chAge, chBaseAge,
                   chSameAsBase, pubPending, pubValAge, pubSameAsBase,
                   flashActive, flashElapsed, burstCount, supDue,
                   supReading, supLoadedAge, supLoadedSameBase, supLoadedRecAge, supPreemptDelta,
                   iwdgMode, iwdgRem, kickedWhileStale, halted, iwdgReset>>

\* Supervisor step 1 (when AllowIsrPreempt): load last timestamps before reading now.
SupervisorLoadLast ==
    /\ AllowIsrPreempt
    /\ SystemAlive
    /\ ~flashActive
    /\ ~supReading
    /\ supDue = 0
    /\ supReading' = TRUE
    /\ supLoadedAge' = chAge
    /\ supLoadedSameBase' = chSameAsBase
    /\ supLoadedRecAge' = recAge
    /\ supPreemptDelta' = 0
    /\ UNCHANGED <<wdtSlow, wdtRecovering, recAge, chAge, chBaseAge, chSameAsBase,
                   pubPending, pubValAge, pubSameAsBase, feedWait, wedged,
                   flashActive, flashElapsed, burstCount, supDue,
                   iwdgMode, iwdgRem, kickedWhileStale, halted, iwdgReset>>

\* Supervisor finishes check & kicks IWDG iff all channels healthy.
SupervisorCheckAndKick ==
    /\ SystemAlive
    /\ ~flashActive
    /\ supDue = 0
    /\ (AllowIsrPreempt => supReading)
    /\ LET effAge(c) ==
               IF AllowIsrPreempt
               THEN IF wdtRecovering /\ supLoadedSameBase[c]
                    THEN Min(MaxAge, supLoadedRecAge + supPreemptDelta)
                    ELSE Min(MaxAge, supLoadedAge[c] + supPreemptDelta)
               ELSE ChannelEffAge(c)
           ok == \A c \in Channels : effAge(c) < Deadline[c]
           allRec == IF AllowIsrPreempt
                     THEN \A c \in Channels : ~supLoadedSameBase[c]
                     ELSE AllChannelsRecovered
       IN IF ok
          THEN /\ IF wdtRecovering /\ allRec
                  THEN /\ wdtRecovering' = FALSE
                       /\ recAge' = 0
                       /\ chBaseAge' = [c \in Channels |-> 0]
                       /\ chSameAsBase' = [c \in Channels |-> FALSE]
                  ELSE UNCHANGED <<wdtRecovering, recAge, chBaseAge, chSameAsBase>>
               /\ iwdgRem' \in ReloadVal(iwdgMode)
               \* Check if we ever kicked while a channel's true stored age >= Deadline
               /\ kickedWhileStale' = (kickedWhileStale \/ ~AllChannelsHealthy)
          ELSE /\ UNCHANGED <<wdtRecovering, recAge, chBaseAge, chSameAsBase, iwdgRem, kickedWhileStale>>
    /\ supDue' = 1
    /\ supReading' = FALSE
    /\ supPreemptDelta' = 0
    /\ supLoadedAge' = [c \in Channels |-> 0]
    /\ supLoadedSameBase' = [c \in Channels |-> FALSE]
    /\ supLoadedRecAge' = 0
    /\ UNCHANGED <<wdtSlow, chAge,
                   pubPending, pubValAge, pubSameAsBase, feedWait, wedged,
                   flashActive, flashElapsed, burstCount,
                   iwdgMode, halted, iwdgReset>>

\* Single-step atomic supervisor check when ~AllowIsrPreempt.
SupervisorAtomicStep ==
    /\ ~AllowIsrPreempt
    /\ SupervisorCheckAndKick

\* Paired flash maintenance entry: timeout_configure_IWDT_slowest() + lock.
EnterSlowModePaired ==
    /\ SystemAlive
    /\ ~flashActive
    /\ ~supReading
    /\ CanEnterSlow
    /\ IF wdtSlow
       THEN /\ flashActive' = TRUE
            /\ flashElapsed' = 0
            /\ burstCount' = NextBurstCount
            /\ UNCHANGED <<wdtSlow, wdtRecovering, recAge, chBaseAge, chSameAsBase, iwdgMode, iwdgRem, halted>>
       ELSE IF ~AllChannelsHealthy
            THEN /\ halted' = TRUE
                 /\ UNCHANGED <<wdtSlow, wdtRecovering, recAge, chBaseAge, chSameAsBase, flashActive,
                                flashElapsed, burstCount, iwdgMode, iwdgRem>>
            ELSE /\ IF wdtRecovering /\ AllChannelsRecovered
                    THEN /\ wdtRecovering' = FALSE
                         /\ recAge' = 0
                         /\ chBaseAge' = [c \in Channels |-> 0]
                         /\ chSameAsBase' = [c \in Channels |-> FALSE]
                    ELSE UNCHANGED <<wdtRecovering, recAge, chBaseAge, chSameAsBase>>
                 /\ wdtSlow' = TRUE
                 /\ iwdgMode' = "SLOW"
                 /\ iwdgRem' \in ReloadVal("SLOW")
                 /\ flashActive' = TRUE
                 /\ flashElapsed' = 0
                 /\ burstCount' = NextBurstCount
                 /\ UNCHANGED <<halted>>
    /\ UNCHANGED <<chAge, pubPending, pubValAge, pubSameAsBase,
                   feedWait, wedged, supDue, supReading, supLoadedAge,
                   supLoadedSameBase, supLoadedRecAge, supPreemptDelta,
                   kickedWhileStale, iwdgReset>>

\* Unpaired slow-mode diagnostic (e.g. doublepulse): enters slow mode without holding flash lock.
EnterSlowModeUnpaired ==
    /\ AllowUnpairedSlow
    /\ SystemAlive
    /\ ~flashActive
    /\ ~supReading
    /\ CanEnterSlow
    /\ IF wdtSlow
       THEN /\ burstCount' = NextBurstCount
            /\ UNCHANGED <<wdtSlow, wdtRecovering, recAge, chBaseAge, chSameAsBase, iwdgMode, iwdgRem, halted>>
       ELSE IF ~AllChannelsHealthy
            THEN /\ halted' = TRUE
                 /\ UNCHANGED <<wdtSlow, wdtRecovering, recAge, chBaseAge, chSameAsBase, burstCount, iwdgMode, iwdgRem>>
            ELSE /\ IF wdtRecovering /\ AllChannelsRecovered
                    THEN /\ wdtRecovering' = FALSE
                         /\ recAge' = 0
                         /\ chBaseAge' = [c \in Channels |-> 0]
                         /\ chSameAsBase' = [c \in Channels |-> FALSE]
                    ELSE UNCHANGED <<wdtRecovering, recAge, chBaseAge, chSameAsBase>>
                 /\ wdtSlow' = TRUE
                 /\ iwdgMode' = "SLOW"
                 /\ iwdgRem' \in ReloadVal("SLOW")
                 /\ burstCount' = NextBurstCount
                 /\ UNCHANGED <<halted>>
    /\ UNCHANGED <<chAge, pubPending, pubValAge, pubSameAsBase,
                   feedWait, wedged, flashActive, flashElapsed, supDue,
                   supReading, supLoadedAge, supLoadedSameBase, supLoadedRecAge,
                   supPreemptDelta, kickedWhileStale, iwdgReset>>

\* Stuck IWDG->SR in iwdg_configure(): reloads once before loop, then halts cleanly.
EnterSlowModeSrStuck ==
    /\ AllowSrStuck
    /\ SystemAlive
    /\ ~flashActive
    /\ ~supReading
    /\ ~wdtSlow
    /\ AllChannelsHealthy
    /\ CanEnterSlow
    /\ halted' = TRUE
    /\ iwdgRem' \in ReloadVal(iwdgMode)
    /\ UNCHANGED <<wdtSlow, wdtRecovering, recAge, chAge, chBaseAge, chSameAsBase,
                   pubPending, pubValAge, pubSameAsBase, feedWait, wedged,
                   flashActive, flashElapsed, burstCount, supDue, supReading,
                   supLoadedAge, supLoadedSameBase, supLoadedRecAge, supPreemptDelta,
                   iwdgMode, kickedWhileStale, iwdgReset>>

\* Flash maintenance exit: timeout_configure_IWDT().
ExitSlowModeOk ==
    /\ SystemAlive
    /\ flashActive
    /\ IF wdtSlow
       THEN /\ wdtSlow' = FALSE
            /\ iwdgMode' = "FAST"
            /\ iwdgRem' \in ReloadVal("FAST")
            /\ IF ~wdtRecovering
               THEN /\ wdtRecovering' = TRUE
                    /\ recAge' = 0
                    /\ chBaseAge' = chAge
                    /\ chSameAsBase' = [c \in Channels |-> TRUE]
                    /\ pubSameAsBase' = [c \in Channels |->
                            pubPending[c] /\ (pubValAge[c] = chAge[c])]
               ELSE UNCHANGED <<wdtRecovering, recAge, chBaseAge, chSameAsBase, pubSameAsBase>>
       ELSE UNCHANGED <<wdtSlow, wdtRecovering, recAge, chBaseAge, chSameAsBase,
                       pubSameAsBase, iwdgMode, iwdgRem>>
    /\ flashActive' = FALSE
    /\ flashElapsed' = 0
    /\ UNCHANGED <<chAge, pubPending, pubValAge, feedWait, wedged, burstCount,
                   supDue, supReading, supLoadedAge, supLoadedSameBase,
                   supLoadedRecAge, supPreemptDelta, kickedWhileStale,
                   halted, iwdgReset>>

ExitSlowModeSrStuck ==
    /\ AllowSrStuck
    /\ SystemAlive
    /\ flashActive
    /\ wdtSlow
    /\ halted' = TRUE
    /\ flashActive' = FALSE
    /\ flashElapsed' = 0
    /\ iwdgRem' \in ReloadVal("SLOW")
    /\ UNCHANGED <<wdtSlow, wdtRecovering, recAge, chAge, chBaseAge, chSameAsBase,
                   pubPending, pubValAge, pubSameAsBase, feedWait, wedged,
                   burstCount, supDue, supReading, supLoadedAge,
                   supLoadedSameBase, supLoadedRecAge, supPreemptDelta,
                   iwdgMode, kickedWhileStale, iwdgReset>>

\* Advance wall clock by 1 model tick (1 ms).
Tick ==
    /\ ~iwdgReset
    \* Healthy unblocked channels start feeding within FeedPeriod.
    /\ (~flashActive /\ ~halted /\ ~supReading) =>
         \A c \in Channels : (~wedged[c]) => (feedWait[c] < FeedPeriod[c])
    \* Supervisor runs on its 1 ms period unless blocked by flash or halt;
    \* allow a bounded 1-tick elapsed-time preemption between last-load and
    \* now-read when every channel has >1 tick of slack (holds in 1 ms exact
    \* configs, whereas scaled 5 ms ticks consume all of MCPWM's 10 ms margin).
    /\ (~flashActive /\ ~halted) =>
         \/ (~supReading /\ supDue > 0)
         \/ (supReading /\ supPreemptDelta < 1 /\
             \A c \in Channels : FeedPeriod[c] + 1 < Deadline[c])
    \* Bounded single flash operation duration (when not halted).
    /\ (flashActive /\ ~halted) => (flashElapsed < MaxFlashTicks)
    /\ IF iwdgRem <= 1
       THEN /\ iwdgRem' = 0
            /\ iwdgReset' = TRUE
       ELSE /\ iwdgRem' = iwdgRem - 1
            /\ iwdgReset' = FALSE
    /\ IF ~halted /\ (~flashActive \/ TickAdvancesInFlash)
       THEN /\ chAge' = [c \in Channels |-> Min(MaxAge, chAge[c] + 1)]
            /\ chBaseAge' = [c \in Channels |->
                    IF wdtRecovering THEN Min(MaxAge, chBaseAge[c] + 1) ELSE 0]
            /\ recAge' = IF wdtRecovering THEN Min(MaxAge, recAge + 1) ELSE 0
            /\ pubValAge' = [c \in Channels |->
                    IF pubPending[c] THEN Min(MaxAge, pubValAge[c] + 1) ELSE 0]
            /\ feedWait' = [c \in Channels |->
                    IF ~flashActive /\ ~wedged[c]
                    THEN Min(MaxAge, feedWait[c] + 1)
                    ELSE feedWait[c]]
            /\ supPreemptDelta' = IF supReading
                                  THEN Min(MaxAge, supPreemptDelta + 1)
                                  ELSE supPreemptDelta
       ELSE UNCHANGED <<chAge, chBaseAge, recAge, pubValAge, feedWait, supPreemptDelta>>
    /\ supDue' = IF ~flashActive /\ supDue > 0 THEN supDue - 1 ELSE supDue
    /\ flashElapsed' = IF flashActive THEN flashElapsed + 1 ELSE 0
    /\ UNCHANGED <<wdtSlow, wdtRecovering, chSameAsBase, pubPending, pubSameAsBase,
                   wedged, flashActive, burstCount, supReading, supLoadedAge,
                   supLoadedSameBase, supLoadedRecAge, iwdgMode,
                   kickedWhileStale, halted>>

TerminalStutter ==
    iwdgReset /\ UNCHANGED vars

Next ==
    \/ \E c \in Channels : ProducerFeedStart(c)
    \/ \E c \in Channels : ProducerFeedStore(c)
    \/ \E c \in Channels : WedgeChannel(c)
    \/ SupervisorLoadLast
    \/ SupervisorCheckAndKick
    \/ SupervisorAtomicStep
    \/ EnterSlowModePaired
    \/ EnterSlowModeUnpaired
    \/ EnterSlowModeSrStuck
    \/ ExitSlowModeOk
    \/ ExitSlowModeSrStuck
    \/ Tick
    \/ TerminalStutter

Spec ==
    Init /\ [][Next]_vars
         /\ WF_vars(Tick)
         /\ WF_vars(SupervisorLoadLast)
         /\ WF_vars(SupervisorCheckAndKick)
         /\ WF_vars(SupervisorAtomicStep)
         /\ WF_vars(ExitSlowModeOk)
         /\ \A c \in Channels :
                WF_vars(ProducerFeedStart(c)) /\ WF_vars(ProducerFeedStore(c))

\* --- Safety & Liveness Properties ---

\* Healthy channels with bounded flash maintenance must not false-halt or IWDG-reset.
NoFalseReset ==
    (\A c \in Channels : ~wedged[c]) => (~halted /\ ~iwdgReset)

\* A lockless read in wdt_channels_healthy never produces unsigned underflow or
\* reloads IWDG when the channel's true stored age was already stale (unless
\* an ISR legitimately fed it or recovery grace applied — wait: let's check!).
NoKickWhenStoredStale ==
    ~kickedWhileStale

\* Reachability audit invariant (expect violation under 1 ms exact configs with
\* AllowIsrPreempt = TRUE): confirms supPreemptDelta > 0 is reachable.
NoIsrPreemptElapsed ==
    supPreemptDelta = 0

\* Exclude unphysical Zeno traces where finite-time operations loop infinitely in 0 ticks.
TimeProgress == []<><<Tick>>_vars

\* A persistently wedged channel cannot evade halt/IWDG reset across arbitrary bursts.
WedgedChannelTriggersReset ==
    TimeProgress => [] ((\E c \in Channels : wedged[c]) => <> (halted \/ iwdgReset))

\* Even after chSysHalt, hardware IWDG timer always reaches 0 (reset).
WedgedAlwaysReachesHardwareReset ==
    TimeProgress => [] ((\E c \in Channels : wedged[c]) => <> iwdgReset)

=============================================================================
