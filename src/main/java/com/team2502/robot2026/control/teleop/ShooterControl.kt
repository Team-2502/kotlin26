package com.team2502.robot2026.control.teleop

import com.team2502.lib.CoroutineRobot.Companion.awaitDriverStationData
import com.team2502.robot2026.subsystems.RobotContainer
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.networktables.NetworkTableInstance
import kotlin.math.PI

class ShooterControl(private val robotContainer: RobotContainer) {
    var state = ShooterState.IDLE
    private val shooterControlNT = NetworkTableInstance.getDefault().getTable("ShooterControl")
    private val shooterSpeed = shooterControlNT.getDoubleTopic("Shooter Speed").getEntry(0.0)
    private val hoodPosition = shooterControlNT.getDoubleTopic("Hood Position").getEntry(0.0)
    enum class ShooterState {
        SHOOTING, IDLE
    }
    init {
        shooterSpeed.setDefault(0.0)
        hoodPosition.setDefault(0.0)
    }


    suspend fun updateLoop() {
        try {
            while (true) {
                awaitDriverStationData()
                if (robotContainer.operatorJoystick.trigger || robotContainer.driverRightJoystick.trigger) {
                    state = ShooterState.SHOOTING
                } else {
                    state = ShooterState.IDLE
                }



                when (state) {
                    ShooterState.SHOOTING -> {
                        val speed = shooterSpeed.get()
                        val position = hoodPosition.get()
                        robotContainer.shooter.setShooterSpeed(speed)
                        robotContainer.shooter.setHoodPosition(position)
                        robotContainer.shooter.pointTo(Rotation2d(PI*robotContainer.operatorJoystick.twist))
                    }
                    ShooterState.IDLE -> {robotContainer.shooter.stop()}
                }
            }
        } finally {
            state = ShooterState.IDLE
            robotContainer.shooter.stop()
        }
    }
}