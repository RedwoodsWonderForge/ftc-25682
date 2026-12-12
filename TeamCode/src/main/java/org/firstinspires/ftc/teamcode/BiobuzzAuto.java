package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;

public class BioBuzzAuto {
    // Constructor
    public BioBuzzAuto() {
        this.init();
    }
    public void init() {
        // Initialize hardware and variables
    }

    // Do the navigate that we want for this auto
    public void navigate() {
        PoseFactory factory = PoseFactory.degrees();

        //start from hive wall 
        Pose startPosition = factory.of(56, 8, 90);

        // Move forward to hive
        Pose Path1 = factory.of(56, 26, 90);

        // See if hive tiped allredy
        
        // If it is tilted up, then prepare to shoot. Shoot 4 polon

        // Move left
        Pose Path2 = factory.of(22.8, 26.1, 90);

        // Move forward to parking zone
        Pose Path3 = factory.of(21.8, 106.4, 90);

        // Move close to the wall
        Pose Park = factory.of(10.5, 106.4, 90);
    
        Path cycle = path(
            line(Path1, Path2, Path3, Park).linear(WhatIsThisFor)
        );
    }
    public voide quickPark() {
        // start in the corner

        //
    }
}

