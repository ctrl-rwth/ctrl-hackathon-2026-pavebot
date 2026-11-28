MODULE PavePickTest
    ! Hardcoded pick test. Standalone: needs NO other Pave module, uses tool0.
    ! P1 hover -> 100 mm above stone: DO1 ON -> taught pick contact (wait 2 s) -> lift (stone held)
    ! -> back down to the same spot -> DO1 OFF (stone goes back on the pallet) -> P1 hover.
    ! Run: Manual, 25 %, PP to Routine PickTest, hold the enabling device, Start.

    PROC PickTest()
        VelSet 100, 250;
        ConfJ \Off;
        ConfL \Off;
        GripLoad load0;
        SetDO ABB_Scalable_IO_0_DO1, 1;      ! vacuum OFF (valve inverted: 1 = off, 0 = on)
        TPWrite "PickTest: -> P1 hover";
        MoveAbsJ [[-161.79,40.51,-31.75,58.30,160.26,-32.24],[9E9,9E9,9E9,9E9,9E9,9E9]], v200, fine, tool0;
        TPWrite "PickTest: -> 100 mm above stone";
        MoveJ Offs(CalcRobT([[-158.12,73.62,16.25,20.39,88.28,-89.48],[9E9,9E9,9E9,9E9,9E9,9E9]], tool0), 0, 0, 100), v60, fine, tool0;
        TPWrite "PickTest: 100 mm above stone, VACUUM ON";
        SetDO ABB_Scalable_IO_0_DO1, 0;      ! 0 = vacuum ON
        TPWrite "PickTest: -> on stone (vacuum already on)";
        MoveAbsJ [[-158.12,73.62,16.25,20.39,88.28,-89.48],[9E9,9E9,9E9,9E9,9E9,9E9]], v20, fine, tool0;
        WaitTime 2;
        TPWrite "PickTest: DO1 = " \Num:=DOutput(ABB_Scalable_IO_0_DO1);
        TPWrite "PickTest: lift 100 mm with stone";
        MoveL Offs(CalcRobT([[-158.12,73.62,16.25,20.39,88.28,-89.48],[9E9,9E9,9E9,9E9,9E9,9E9]], tool0), 0, 0, 100), v50, fine, tool0;
        WaitTime 3;
        TPWrite "PickTest: DO1 = " \Num:=DOutput(ABB_Scalable_IO_0_DO1);
        TPWrite "PickTest: back down";
        MoveAbsJ [[-158.12,73.62,16.25,20.39,88.28,-89.48],[9E9,9E9,9E9,9E9,9E9,9E9]], v20, fine, tool0;
        TPWrite "PickTest: VACUUM OFF";
        SetDO ABB_Scalable_IO_0_DO1, 1;      ! 1 = vacuum OFF
        WaitTime 2;
        MoveL Offs(CalcRobT([[-158.12,73.62,16.25,20.39,88.28,-89.48],[9E9,9E9,9E9,9E9,9E9,9E9]], tool0), 0, 0, 100), v50, fine, tool0;
        MoveAbsJ [[-161.79,40.51,-31.75,58.30,160.26,-32.24],[9E9,9E9,9E9,9E9,9E9,9E9]], v200, fine, tool0;
        ConfJ \On;
        ConfL \On;
        TPWrite "PickTest: done";
    ENDPROC
ENDMODULE
