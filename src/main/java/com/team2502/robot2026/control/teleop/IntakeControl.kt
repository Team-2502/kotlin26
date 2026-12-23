package com.team2502.robot2026.control.teleop

import com.team2502.lib.CoroutineRobot.Companion.awaitDriverStationData
import com.team2502.robot2026.subsystems.RobotContainer

class IntakeControl(private val robotContainer: RobotContainer) {
	var state = IntakeState.IDLE
	enum class IntakeState {
		IN, OUT, IDLE
	}


	suspend fun updateLoop() {
		try {
			while (true) {
				awaitDriverStationData()
				if (robotContainer.operatorJoystick.trigger || robotContainer.driverRightJoystick.trigger) {
					state = IntakeState.IN
				} else if (robotContainer.operatorJoystick.middleThumbButton) {
					state = IntakeState.OUT
				} else {
					state = IntakeState.IDLE
				}

				when (state) {
					IntakeState.IN -> {robotContainer.intake.intake()}
					IntakeState.OUT -> {robotContainer.intake.outtake()}
					IntakeState.IDLE -> {robotContainer.intake.stop()}
				}
			}
		} finally {
		    state = IntakeState.IDLE
			robotContainer.intake.stop()
		}
	}
}