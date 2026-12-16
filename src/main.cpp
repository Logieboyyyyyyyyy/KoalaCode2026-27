#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "liblvgl/llemu.h"
#include "liblvgl/llemu.hpp"
#include "mvlib/types.hpp"
#include "mvlib/watches.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/adi.h"
#include "pros/imu.hpp"
#include "pros/llemu.hpp"
#include "pros/misc.h"
#include "pros/misc.hpp"
#include "pros/motor_group.hpp"
#include "pros/motors.h"
#include "pros/motors.hpp"
#include "pros/rtos.hpp"
#include "pros/apix.h" // IWYU pragma: keep
#include <cstdio>
#include <sys/_intsup.h>
#include <sys/types.h>
#include "mvlib/api.hpp" // IWYU pragma: keep
#include "mvlib/Optional/lemlib.hpp"
#define MVLIB_USE_SIMPLES // Optional; for more concise code


// =========================================================
// Port configuration
// #reigon portConfig
// =========================================================
pros::Controller master(pros::E_CONTROLLER_MASTER);

pros::MotorGroup cascade({-6,8}, pros::MotorGear::green);
pros::Motor ratchet(7, pros::MotorGear::green);
pros::Motor toggle(13, pros::MotorGear::green);

// Left and right drive motors for the drivetrain.
pros::MotorGroup leftDt({-1,-2}, pros::MotorGear::blue);
pros::MotorGroup rightDt({3,4}, pros::MotorGear::blue);

// Sensors for odometry
pros::Imu imu(12);
pros::Rotation horizontal(9);
pros::Rotation vertical(-14);

// #endreigon

// =========================================================
// lemlib config
// #reigon lemlibConfig
// =========================================================

lemlib::TrackingWheel horizontalTracker(
	&horizontal, 
	lemlib::Omniwheel::NEW_2, 
	0
);
lemlib::TrackingWheel verticalTracker(
	&vertical, 
	lemlib::Omniwheel::NEW_2, 
	0
);

// Tell LemLib which sensors are being used for odometry.
lemlib::OdomSensors sensors(
	&verticalTracker, 
	nullptr,
	&horizontalTracker, 
	nullptr,
	&imu
);

// Drivetrain values for the robot's physical dimensions and drive setup.
lemlib::Drivetrain drive(
	&leftDt, 
	&rightDt,
	10,
	lemlib::Omniwheel::NEW_275,
	450,
	2
);

// PID settings for lateral movement
lemlib::ControllerSettings lateral(
	20,
	0,
	150,
	0,
	0.2,
	100,
	1,
	500,
	0
);

// PID settings for angular movement
lemlib::ControllerSettings angular(
	4,
	0,
	25,
	0,
	.5,
	100,
	2,
	300,
	0
);

// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttle_curve(
	3, // joystick deadband out of 127
    10, // minimum output where drivetrain will move out of 127
    1.019 // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steer_curve(
	2, // joystick deadband out of 127
    5, // minimum output where drivetrain will move out of 127
    1.019 // expo curve gain
);

// Build the chassis object using the drivetrain, PID settings, and sensors.
lemlib::Chassis chassis(
	drive,
	lateral,
	angular,
	sensors,
	&throttle_curve,
	&steer_curve
);

// #endreigon

// =========================================================
// Variable definitions
// #reigon variables
// =========================================================
//Constant variables
const bool DEBUG = false;
const bool GREYSON = false;
const int PIDTune = 0; //0 = disabled, 1 = angular, 2 = liniar
const float CASCADE_DPI = (10.0/9.0)*(9.0/7.0)*(9.0/3.5)*(1369.0/26.5);
const std::string AUTOS[] = {"red", "right", "skills"};

//Non Constant variables
int timer = 105000;
int auton = 0; 
int cascadeTarget = 0;
bool inputsEnabled = false;
bool manualCascade = false;

// #endreigon

// =========================================================
// Hot motor detection
// #reigon hotMotorDetect
// =========================================================
std::string hotMotors() {
	if (DEBUG) {printf("hotMotors\n");}
	std::string hotMotors = "";
	for (int i = 0; i < 3; i++) {
		if (leftDt.is_over_temp(i) && !(leftDt.get_voltage(i) == PROS_ERR)) {
			hotMotors += "Left-Drivetrain " + std::to_string(i) + " ";
		}
		if (rightDt.is_over_temp(i) && !(rightDt.get_voltage(i) == PROS_ERR)) {
			hotMotors += "Right-Drivetrain " + std::to_string(i) + " ";
		}
	}
	if (cascade.is_over_temp(0) && !(cascade.get_voltage(0) == PROS_ERR)) {
		hotMotors += "Cascade 0";
	}
	if (cascade.is_over_temp(1) && !(cascade.get_voltage(1) == PROS_ERR)) {
		hotMotors += "Cascade 1";
	}
	if (ratchet.is_over_temp() && !(ratchet.get_voltage() == PROS_ERR)) {
		hotMotors += "ratchet ";
	}
	if (!(hotMotors == "")) {
	}

	return hotMotors;
}

// #endreigon
// =========================================================
// autoSelector
// #reigon autoSelector
// =========================================================
void autoSelector(){
	if (DEBUG) {printf("autoSelector\n");}
	if (pros::lcd::read_buttons() == LCD_BTN_LEFT) {
		auton--;
		if (auton < 0) {
			auton = sizeof(AUTOS)-1;
		}
		while (pros::lcd::read_buttons() == LCD_BTN_LEFT) {
			pros::delay(50);
		}
	} else if (pros::lcd::read_buttons() == LCD_BTN_RIGHT) {
		auton++;
		if (auton > sizeof(AUTOS)-1) {
			auton = 0;
		}
		while (pros::lcd::read_buttons() == LCD_BTN_RIGHT) {
			pros::delay(50);
		}
	}
}
// #endreigon
// ========================================================= 
// Robot startup
// #reigon init
// =========================================================
void initialize() {
	if (DEBUG) {printf("initialize\n");}
	// Initialize the V5 LCD screen for DEBUG output.
	pros::lcd::initialize();

	// Calibrate the chassis before autonomous/opcontrol begins.
	chassis.calibrate();
	leftDt.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	rightDt.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

	// Set the zero position of the cascade and shoulder motors to their current positions.
	cascade.set_zero_position(0);
	cascade.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

	auto& logger = mvlib::Logger::getInstance();
	logger.setBuildDate(__DATE__);
	mvlib::setOdom(&chassis);
	logger.setRobot({
		.leftDrivetrain = &leftDt,
		.rightDrivetrain = &rightDt
	});
	// logger.watch(
	// 	"Battery Voltage (V)", mvlib::LogLevel::INFO,
	// 	mvlib::WatchMode::onInterval, 1000,
	// 	[]() { return pros::battery::get_voltage() / 1000.0; }
	// );
	// logger.watch(
	// 	"CascadePOS (Deg)", mvlib::LogLevel::INFO,
	// 	mvlib::WatchMode::onInterval, 500,
	// 	[]() 
	// 	{return (cascade.get_position(1)+cascade.get_position(0)/2)/CASCADE_DPI;}
	// );
	// logger.watch(
	// 	"Ratchet Claw Veo (rpm)", mvlib::LogLevel::INFO, 
	// 	mvlib::WatchMode::onInterval, 500, []() 
	// 	{return ratchet.get_actual_velocity();}
	// );
	// logger.watch(
	// 	"Ratchet Claw Commanded Veo (rpm)", mvlib::LogLevel::INFO, 
	// 	mvlib::WatchMode::onInterval, 500, []() 
	// 	{return ratchet.get_target_velocity();}
	// );
	// logger.watch(
	// 	"Toggle Veo (rpm)", mvlib::LogLevel::INFO, 
	// 	mvlib::WatchMode::onInterval, 500, []() 
	// 	{return toggle.get_actual_velocity();}
	// );
	// logger.watch(
	// 	"Toggle Commanded Veo (rpm)", mvlib::LogLevel::INFO, 
	// 	mvlib::WatchMode::onInterval, 500, []() 
	// 	{return toggle.get_target_velocity();}
	// );

	if(!DEBUG){logger.start();}
	
	// Background task that continuously prints the robot's current field position.
	pros::Task displayInfo([&]() {
		while (true) {
			pros::lcd::print(0, "X: %f", chassis.getPose().x);
			pros::lcd::print(1, "Y: %f", chassis.getPose().y);
			pros::lcd::print(2, "Theta: %f", fmod(chassis.getPose().theta, 360));
			pros::lcd::print(3, "Hot Motors: %s", hotMotors().c_str());
			if (pros::competition::is_disabled()) {
				autoSelector();
				pros::lcd::print(4, "Auton: %s", AUTOS[auton]);
			} else {pros::lcd::clear_line(4);}
			pros::delay(500);
		}
	});
}
// #endreigon
// =========================================================
// Autons
// #reigon autos
// =========================================================
void redAuton() {
	if (DEBUG) {printf("redAuton\n");}
	toggle.move_relative(-720*2, 200);	
	cascade.move_absolute(2.5*CASCADE_DPI, 200);
	pros::delay(200);
	chassis.moveToPose(-16, -13, 45, 2000, {.forwards=false}, false);
	ratchet.move_velocity(200);
	pros::delay(500);
	chassis.moveToPoint(-10, -5, 2000, {}, false);
	ratchet.move_velocity(0);
	chassis.turnToHeading(90, 1000);
	chassis.moveToPose(-34, -5, 45, 2000);
	ratchet.move_velocity(-200);
	chassis.moveToPose(-46, -16, 45, 2000);
}
void rightAuton() {
	if (DEBUG) {printf("rightAuton\n");}
}
void skillsAuton() {
	if (DEBUG) {printf("skillsAuton\n");}
}

//Run the selected autonimous
void runAuto() {
	if (DEBUG) {printf("runAuto\n");}
	inputsEnabled = false;
	switch (PIDTune) {
		case 0: 
		default: break;
	}
	if (!(horizontal.get_angle() == PROS_ERR || vertical.get_angle() == PROS_ERR)) {
		switch (auton) {
			case 0: redAuton(); break;
			case 1: rightAuton(); break;
			case 2: skillsAuton(); break;
			default: break;
		}
	} else {
		leftDt.move_velocity(200);
		rightDt.move_voltage(200);
		pros::delay(500);
		leftDt.brake();
		rightDt.brake();
	}
	master.rumble(". . .");
	inputsEnabled = true;
}
// #endreigon

// =========================================================
// DriverControl
// #reigon driverCon
// =========================================================
void controlerDisplay() {
	if (DEBUG) {printf("controlerDisplay\n");}
	while (true) {
		if (pros::competition::is_connected()) {
			if (
				!pros::competition::is_disabled() &&
				!pros::competition::is_autonomous()
			) {
				master.clear_line(2);
				master.print(2, 0, "Time (seconds): %d", timer/1000);
				pros::delay(1000);
				timer -= 1000;
				if (timer == 15000) {
					master.rumble("---");
				}
			} 
		} else {
			timer = 105000;
			pros::delay(50);
		}
	}
}

template <typename MotorT>
void buttonHold(pros::controller_digital_e_t fwdButton, pros::controller_digital_e_t revButton, MotorT& motor, int voltage = 12000) {
	if (master.get_digital(fwdButton)) {
		motor.move_voltage(voltage);
	} else if (master.get_digital(revButton)) {
		motor.move_voltage(-voltage);
	} else {
		motor.brake();
	}
}

void opcontrol() { 
	if (DEBUG) {printf("opcontrol\n");}
	inputsEnabled = true;
	pros::Task condisplay(controlerDisplay);

	leftDt.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	rightDt.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);

	while (true) {
		if (inputsEnabled) {
			if (GREYSON) {
				chassis.tank(-master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y), 
						    -master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y));
			} else {
				chassis.arcade(-master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y), 
							       master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X));
			}

			buttonHold(pros::E_CONTROLLER_DIGITAL_R2, 
				       pros::E_CONTROLLER_DIGITAL_R1, ratchet);

			buttonHold(pros::E_CONTROLLER_DIGITAL_B, 
				       pros::E_CONTROLLER_DIGITAL_Y, toggle);

			if (manualCascade) {
				buttonHold(pros::E_CONTROLLER_DIGITAL_L2, 
					       pros::E_CONTROLLER_DIGITAL_L1, cascade);
			} else {
				if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
					cascadeTarget = 0;
				} else if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
					cascadeTarget+=6;
				} else if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)) {
					cascadeTarget-=6;
				}
				cascade.move_absolute(cascadeTarget*CASCADE_DPI, 200);
			}
		}
		pros::delay(20);
	}
	
}

// #endreigon
// =========================================================
// pidTuning
// #reigon pidTune
// =========================================================

void autonomous() {
	if (DEBUG) {printf("autonomous\n");}
	if (PIDTune == 0){ runAuto();} 
	else if (PIDTune == 1){
		chassis.turnToHeading(90, 9999999);
		chassis.turnToHeading(0, 9999999);
		chassis.turnToHeading(180, 9999999);
		chassis.turnToHeading(0, 9999999);
		
	} else {
		chassis.moveToPoint(0, 24, 9999999);
		chassis.moveToPoint(0, 0, 9999999, {.forwards = false});
		chassis.moveToPoint(0, 12, 9999999);
		chassis.moveToPoint(0, 0, 9999999, {.forwards = false});
	}
}
// #endreigon