#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/distance_sensor.h>
#include <webots/microphone.h>
#include <webots/speaker.h>
#include <webots/led.h>
#include <webots/emitter.h>
#include <webots/camera.h>
#include <webots/lidar.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdbool.h>

#define TIME_STEP 64
#define MAX_SPEED 6.28
#define SOUND_THRESHOLD 0.6  // Adjust this value (0.0 to 1.0)
#define EMERGENCY_DURATION 10000  // 10 seconds in milliseconds

// Global variables
bool emergency_mode = false;
int emergency_timer = 0;
int led_blink_counter = 0;
bool sound_detected = false;

// Function to calculate sound volume from microphone buffer
double calculate_sound_volume(const short *buffer, int buffer_size) {
    if (buffer == NULL || buffer_size == 0) {
        return 0.0;
    }
    
    double sum = 0.0;
    for (int i = 0; i < buffer_size; i++) {
        double normalized = buffer[i] / 32768.0;
        sum += normalized * normalized;
    }
    
    double rms = sqrt(sum / buffer_size);
    return rms;
}

// Function to send message to UI via emitter
void send_ui_message(WbDeviceTag emitter, const char *message) {
    if (emitter != 0) {
        wb_emitter_send(emitter, message, strlen(message) + 1);
    }
    printf("[UI MESSAGE] %s\n", message);
}

int main(int argc, char **argv) {
    wb_robot_init();
    
    printf("\n======================================\n");
    printf("  EMERGENCY DETECTION SYSTEM v1.0\n");
    printf("======================================\n\n");
    
    // ========== GET ALL DEVICES ==========
    
    // Motors 
    WbDeviceTag left_motor = wb_robot_get_device("left wheel motor");
    WbDeviceTag right_motor = wb_robot_get_device("right wheel motor");
    
    // Distance Sensor 
    WbDeviceTag distance_sensor = wb_robot_get_device("distance sensor");
    WbDeviceTag distance_sensor1 = wb_robot_get_device("distance sensor(1)");
    
    // LED 
    WbDeviceTag led = wb_robot_get_device("led");
    
    // Emitter 
    WbDeviceTag emitter = wb_robot_get_device("emitter");
    
    // Speaker 
    WbDeviceTag speaker = wb_robot_get_device("speaker");
    
    
    // MICROPHONE 
    WbDeviceTag microphone = wb_robot_get_device("microphone");
    
    printf("Checking devices...\n\n");
    
    //  INITIALIZE MOTORS 
    if (left_motor != 0 && right_motor != 0) {
        wb_motor_set_position(left_motor, INFINITY);
        wb_motor_set_position(right_motor, INFINITY);
        wb_motor_set_velocity(left_motor, 0.0);
        wb_motor_set_velocity(right_motor, 0.0);
        printf(" Motors initialized (left wheel motor, right wheel motor)\n");
    } else {
        printf(" ERROR: Motors not found!\n");
    }
    
    //  ENABLE DISTANCE SENSORS 
    if (distance_sensor != 0) {
        wb_distance_sensor_enable(distance_sensor, TIME_STEP);
        printf(" Distance sensor enabled\n");
    } else {
        printf(" Distance sensor not found\n");
    }
    
    if (distance_sensor1 != 0) {
        wb_distance_sensor_enable(distance_sensor1, TIME_STEP);
        printf(" Distance sensor(1) enabled\n");
    } else {
        printf(" Distance sensor(1) not found\n");
    }
    
    //  ENABLE LED
    if (led != 0) {
        wb_led_set(led, 0);  // Start with LED off
        printf(" LED initialized\n");
    } else {
        printf(" WARNING: LED not found!\n");
    }
    
    //  ENABLE EMITTER 
    if (emitter != 0) {
        printf(" Emitter initialized\n");
    } else {
        printf(" WARNING: Emitter not found!\n");
    }
    
    // ENABLE SPEAKER 
    if (speaker != 0) {
        printf(" Speaker initialized\n");
    } else {
        printf(" WARNING: Speaker not found!\n");
    }
    
    
    //  ENABLE MICROPHONE (TO BE ADDED) 
    if (microphone != 0) {
        wb_microphone_enable(microphone, TIME_STEP);
        printf(" MICROPHONE ENABLED - Sound detection active!\n");
    } else {
        printf(" WARNING: Microphone NOT found!\n");
        printf("   Please add Microphone device to robot\n");
        printf("   Right-click robot → Add New → Microphone\n");
        printf("   Set name to 'microphone'\n");
    }
    
    printf("\n======================================\n");
    printf("System Status:\n");
    printf("  Sound Threshold: %.2f\n", SOUND_THRESHOLD);
    printf("  Emergency Duration: %d ms\n", EMERGENCY_DURATION);
    
    if (microphone != 0) {
        printf("  Microphone: READY \n");
        printf("  Status: LISTENING FOR LOUD NOISES\n");
    } else {
        printf("  Microphone: NOT INSTALLED \n");
        printf("  Status: DEMO MODE (No sound detection)\n");
    }
    printf("======================================\n\n");
    
    send_ui_message(emitter, "System: Emergency detection controller started");
    
    // FOR TESTING: Simulate emergency after 5 seconds if no microphone
    int test_counter = 0;
    bool test_mode = (microphone == 0);
    
    //  MAIN CONTROL LOOP 
    while (wb_robot_step(TIME_STEP) != -1) {
        
        // Read distance sensors
        double ds_value = 0, ds1_value = 0;
        if (distance_sensor != 0) ds_value = wb_distance_sensor_get_value(distance_sensor);
        if (distance_sensor1 != 0) ds1_value = wb_distance_sensor_get_value(distance_sensor1);
        
        //  SOUND DETECTION (IF MICROPHONE EXISTS) 
        if (microphone != 0) {
            const short *sound_buffer = wb_microphone_get_sample_data(microphone);
            int buffer_size = wb_microphone_get_sample_size(microphone);
            
            if (sound_buffer != NULL && buffer_size > 0) {
                double volume = calculate_sound_volume(sound_buffer, buffer_size);
                
                // Detect loud noise
                if (volume > SOUND_THRESHOLD && !emergency_mode) {
                    emergency_mode = true;
                    sound_detected = true;
                    emergency_timer = EMERGENCY_DURATION;
                    
                    printf("\n");
                    printf("\n");
                    printf("  EMERGENCY: LOUD NOISE DETECTED!   \n");
                    printf("\n");
                    printf("Volume: %.3f (Threshold: %.2f)\n", volume, SOUND_THRESHOLD);
                    printf("Activating emergency response...\n\n");
                    
                    // Send UI alert
                    char alert_msg[256];
                    sprintf(alert_msg, " EMERGENCY: Loud noise detected! Volume: %.3f", volume);
                    send_ui_message(emitter, alert_msg);
                }
                
                // Show volume when above 10% of threshold
                if (volume > SOUND_THRESHOLD * 0.1) {
                    printf("Volume: %.3f\r", volume);
                    fflush(stdout);
                }
            }
        }
        // ========== TEST MODE (NO MICROPHONE) ==========
        else if (test_mode) {
            test_counter += TIME_STEP;
            
            // Trigger test emergency after 5 seconds
            if (test_counter > 5000 && !emergency_mode) {
                emergency_mode = true;
                sound_detected = true;
                emergency_timer = EMERGENCY_DURATION;
                test_mode = false;  // Only test once
                
                printf("\n");
                printf("\n");
                printf(" TEST MODE: Simulating Emergency  \n");
                printf("\n");
                printf("(This is a demo - add microphone for real detection)\n\n");
                
                send_ui_message(emitter, " TEST: Simulated emergency (no microphone)");
            }
        }
        
        // ========== EMERGENCY MODE ACTIVE ==========
        if (emergency_mode) {
            emergency_timer -= TIME_STEP;
            
            // ===== LED BLINKING =====
            if (led != 0) {
                led_blink_counter += TIME_STEP;
                if (led_blink_counter < 250) {
                    wb_led_set(led, 1);  // LED ON (Red blinking)
                } else if (led_blink_counter < 500) {
                    wb_led_set(led, 0);  // LED OFF
                } else {
                    led_blink_counter = 0;
                }
            }
            
            // SPEAKER ALERT 
            if (speaker != 0) {
                // wb_speaker_play_sound(speaker, speaker, "emergency_siren.wav", 1.0, 1.0, 0.0, true);
            }
            
            // ===== NAVIGATE TO SOUND SOURCE =====
            if (sound_detected && left_motor != 0 && right_motor != 0) {
                double left_speed = MAX_SPEED * 0.5;
                double right_speed = MAX_SPEED * 0.5;
                
                // Obstacle avoidance using distance sensors
                if (ds_value > 80.0) {
                    printf(" Obstacle detected front! Turning...\n");
                    left_speed = -MAX_SPEED * 0.3;
                    right_speed = MAX_SPEED * 0.3;
                } else if (ds1_value > 80.0) {
                    printf(" Obstacle detected! Turning...\n");
                    left_speed = MAX_SPEED * 0.3;
                    right_speed = -MAX_SPEED * 0.3;
                } else {
                    printf(" Moving toward sound source...\r");
                    fflush(stdout);
                }
                
                wb_motor_set_velocity(left_motor, left_speed);
                wb_motor_set_velocity(right_motor, right_speed);
            }
            
            //  END EMERGENCY 
            if (emergency_timer <= 0) {
                emergency_mode = false;
                sound_detected = false;
                
                printf("\n\n");
                printf("\n");
                printf("  Emergency Response Complete     \n");
                printf("\n");
                printf("Returning to normal operation...\n\n");
                
                // Stop everything
                if (left_motor != 0) wb_motor_set_velocity(left_motor, 0.0);
                if (right_motor != 0) wb_motor_set_velocity(right_motor, 0.0);
                if (led != 0) wb_led_set(led, 0);
                if (speaker != 0) {
                    // wb_speaker_stop(speaker, "emergency_siren.wav");
                }
                
                send_ui_message(emitter, " System: Emergency resolved - Normal operation");
            }
        }
        //  NORMAL MODE 
        else {
            // Robot idle
            if (left_motor != 0) wb_motor_set_velocity(left_motor, 0.0);
            if (right_motor != 0) wb_motor_set_velocity(right_motor, 0.0);
            if (led != 0) wb_led_set(led, 0);
        }
    }
    
    wb_robot_cleanup();
    return 0;
}