#include <Arduino.h>
#include "DH.h"
#include "Kinematics.h"
#include "RoboticsUtils.h"

// Create Cartesian robot with analytical IK support
DH cartesian(3, RobotType::CARTESIAN);

void printSeparator(const char* title) {
    Serial.println();
    Serial.print("============== ");
    Serial.print(title);
    Serial.println(" ==============");
}

void testBasicFunctionality() {
    printSeparator("Basic Cartesian Robot Setup");
    
    // Cartesian robot setup
    cartesian.setJointParameters(0, M_PI/2, 0.0, 0.0, M_PI/2, JointType::PRISMATIC); // Z axis 
    cartesian.setJointParameters(1, M_PI/2, 0.0, 0.0, M_PI/2, JointType::PRISMATIC); // X axis
    cartesian.setJointParameters(2, 0, 0.0, 0.0, -M_PI/2, JointType::PRISMATIC);     // Y axis

    // Set joint limits
    cartesian.setJointLimits(1, 0, 400);  // X axis limits
    cartesian.setJointLimits(2, 0, 600);  // Y axis limits
    cartesian.setJointLimits(0, 0, 300);  // Z axis limits

    // Set initial joint positions
    cartesian.setJointPosition(0, 100);
    cartesian.setJointPosition(1, 100);
    cartesian.setJointPosition(2, 100);

    // Forward kinematics
    Serial.println("\n--- Forward Kinematics ---");
    Eigen::Matrix4f fk_result = forward_kinematics(cartesian);
    RoboticsUtils::print_matrix(fk_result);

    // End effector position (Euler angles)
    Serial.println("\n--- End effector pose (Euler) ---");
    Eigen::VectorXf ef_pos = cartesian.getEndEffectorPose();
    Serial.print("Position (X,Y,Z): ");
    Serial.print(ef_pos(0)); Serial.print(", ");
    Serial.print(ef_pos(1)); Serial.print(", ");
    Serial.print(ef_pos(2)); Serial.println();
    Serial.print("Orientation (R,P,Y): ");
    Serial.print(ef_pos(3)); Serial.print(", ");
    Serial.print(ef_pos(4)); Serial.print(", ");
    Serial.print(ef_pos(5)); Serial.println();
}

void testQuaternionRepresentation() {
    printSeparator("Quaternion Representation");
    
    // Get pose with quaternion
    Eigen::VectorXf ef_pose_quat = cartesian.getEndEffectorPoseQuaternion();
    Serial.print("Position (X,Y,Z): ");
    Serial.print(ef_pose_quat(0)); Serial.print(", ");
    Serial.print(ef_pose_quat(1)); Serial.print(", ");
    Serial.print(ef_pose_quat(2)); Serial.println();
    Serial.print("Quaternion (w,x,y,z): ");
    Serial.print(ef_pose_quat(3)); Serial.print(", ");
    Serial.print(ef_pose_quat(4)); Serial.print(", ");
    Serial.print(ef_pose_quat(5)); Serial.print(", ");
    Serial.print(ef_pose_quat(6)); Serial.println();
    
    // Verify quaternion is normalized
    float quat_norm = sqrt(ef_pose_quat(3)*ef_pose_quat(3) + 
                          ef_pose_quat(4)*ef_pose_quat(4) + 
                          ef_pose_quat(5)*ef_pose_quat(5) + 
                          ef_pose_quat(6)*ef_pose_quat(6));
    Serial.print("Quaternion norm (should be 1.0): ");
    Serial.println(quat_norm, 6);
}

void testWorkspaceAnalysis() {
    printSeparator("Workspace Analysis");
    
    Serial.print("Maximum reach: ");
    Serial.print(cartesian.getMaxReach());
    Serial.println(" mm");
    Serial.print("Minimum reach: ");
    Serial.print(cartesian.getMinReach());
    Serial.println(" mm");
    
    // Test various positions
    struct TestPoint {
        float x, y, z;
        const char* description;
    };
    
    TestPoint points[] = {
        {200, 300, 150, "Center of workspace"},
        {400, 600, 300, "Corner (max limits)"},
        {0, 0, 0, "Origin (min limits)"},
        {500, 300, 150, "X beyond limit"},
        {200, 700, 150, "Y beyond limit"},
        {200, 300, 400, "Z beyond limit"},
        {-50, 300, 150, "Negative X"}
    };
    
    Serial.println("\n--- Reachability Tests ---");
    for (int i = 0; i < 7; i++) {
        Eigen::Vector3f pos(points[i].x, points[i].y, points[i].z);
        bool reachable = cartesian.isPositionReachable(pos);
        
        Serial.print(points[i].description);
        Serial.print(" (");
        Serial.print(pos(0)); Serial.print(", ");
        Serial.print(pos(1)); Serial.print(", ");
        Serial.print(pos(2)); Serial.print("): ");
        Serial.println(reachable ? "REACHABLE" : "NOT REACHABLE");
    }
}

void testSingularityDetection() {
    printSeparator("Singularity Detection");
    
    // For Cartesian robots, manipulability should be constant (no singularities)
    // But let's test it at different configurations
    struct Config {
        float z, x, y;
        const char* description;
    };
    
    Config configs[] = {
        {150, 200, 300, "Mid workspace"},
        {0, 0, 0, "Origin"},
        {300, 400, 600, "Max extension"},
        {150, 200, 0, "Y at minimum"},
        {0, 400, 300, "Z at minimum"}
    };
    
    for (int i = 0; i < 5; i++) {
        cartesian.setJointPosition(0, configs[i].z);
        cartesian.setJointPosition(1, configs[i].x);
        cartesian.setJointPosition(2, configs[i].y);
        
        float manip = cartesian.computeManipulability();
        bool singular = cartesian.isNearSingularity(0.01);
        
        Serial.print(configs[i].description);
        Serial.print(" - Manipulability: ");
        Serial.print(manip, 6);
        Serial.print(", Near singularity: ");
        Serial.println(singular ? "YES" : "NO");
    }
}

void testAnalyticalIK() {
    printSeparator("Analytical Inverse Kinematics");
    
    // Test multiple target positions
    struct Target {
        float x, y, z;
        const char* description;
    };
    
    Target targets[] = {
        {150, 150, 150, "Cube diagonal"},
        {350, 500, 250, "Far corner"},
        {50, 50, 50, "Near origin"},
        {200, 400, 0, "On XY plane"},
        {0, 0, 300, "Top center"}
    };
    
    for (int i = 0; i < 5; i++) {
        Serial.print("\n--- Target: ");
        Serial.print(targets[i].description);
        Serial.println(" ---");
        
        Eigen::Matrix4f desiredTransform;
        desiredTransform.setIdentity();
        desiredTransform(0, 3) = targets[i].x;
        desiredTransform(1, 3) = targets[i].y;
        desiredTransform(2, 3) = targets[i].z;
        
        // Check reachability first
        Eigen::Vector3f targetPos(targets[i].x, targets[i].y, targets[i].z);
        bool reachable = cartesian.isPositionReachable(targetPos);
        Serial.print("Target (");
        Serial.print(targetPos(0)); Serial.print(", ");
        Serial.print(targetPos(1)); Serial.print(", ");
        Serial.print(targetPos(2)); Serial.print(") is ");
        Serial.println(reachable ? "REACHABLE" : "NOT REACHABLE");
        
        if (reachable) {
            // Test analytical IK
            unsigned long start = micros();
            std::vector<Eigen::VectorXf> solutions;
            int num_solutions = inverse_kinematics_analytical(cartesian, desiredTransform, solutions);
            unsigned long analytical_time = micros() - start;
            
            Serial.print("Analytical IK: ");
            Serial.print(num_solutions);
            Serial.print(" solution(s) in ");
            Serial.print(analytical_time);
            Serial.println(" us");
            
            if (num_solutions > 0) {
                Serial.print("Solution: Z=");
                Serial.print(solutions[0](0));
                Serial.print(", X=");
                Serial.print(solutions[0](1));
                Serial.print(", Y=");
                Serial.println(solutions[0](2));
                
                // Verify solution
                cartesian.setJointPositions(solutions[0]);
                Eigen::Matrix4f verify = forward_kinematics(cartesian);
                Eigen::Vector3f result_pos = verify.block<3,1>(0,3);
                float error = (result_pos - targetPos).norm();
                Serial.print("Verification error: ");
                Serial.print(error, 6);
                Serial.println(" mm");
            }
        }
    }
}

void testIKComparison() {
    printSeparator("IK Method Comparison");
    
    // Set a target position
    Eigen::Matrix4f target;
    target.setIdentity();
    target(0, 3) = 250;  // X
    target(1, 3) = 350;  // Y
    target(2, 3) = 200;  // Z
    
    Serial.print("Target position: (");
    Serial.print(target(0, 3)); Serial.print(", ");
    Serial.print(target(1, 3)); Serial.print(", ");
    Serial.print(target(2, 3)); Serial.println(")");
    
    // Reset to a different starting position
    cartesian.setJointPosition(0, 50);
    cartesian.setJointPosition(1, 50);
    cartesian.setJointPosition(2, 50);
    
    // Analytical IK
    unsigned long start = micros();
    Eigen::VectorXf analytical_sol;
    bool analytical_success = inverse_kinematics_cartesian(cartesian, target, analytical_sol);
    unsigned long analytical_time = micros() - start;
    
    // Reset position for fair comparison
    cartesian.setJointPosition(0, 50);
    cartesian.setJointPosition(1, 50);
    cartesian.setJointPosition(2, 50);
    
    // Numerical IK
    start = micros();
    Eigen::VectorXf numerical_sol;
    bool numerical_success = inverse_kinematics(cartesian, target, numerical_sol);
    unsigned long numerical_time = micros() - start;
    
    Serial.println("\n--- Results ---");
    Serial.print("Analytical IK: ");
    Serial.print(analytical_success ? "SUCCESS" : "FAILED");
    Serial.print(", Time: ");
    Serial.print(analytical_time);
    Serial.println(" us");
    if (analytical_success) {
        Serial.print("  Solution: ");
        RoboticsUtils::print_vector(analytical_sol);
    }
    
    Serial.print("Numerical IK: ");
    Serial.print(numerical_success ? "SUCCESS" : "FAILED");
    Serial.print(", Time: ");
    Serial.print(numerical_time);
    Serial.println(" us");
    if (numerical_success) {
        Serial.print("  Solution: ");
        RoboticsUtils::print_vector(numerical_sol);
    }
    
    if (analytical_success && numerical_success) {
        Serial.print("Speed improvement: ");
        Serial.print((float)numerical_time / analytical_time);
        Serial.println("x faster");
        
        float solution_diff = (analytical_sol - numerical_sol).norm();
        Serial.print("Solution difference: ");
        Serial.print(solution_diff, 6);
        Serial.println(" mm");
    }
}

void testCachingPerformance() {
    printSeparator("Transform Caching Performance");
    
    const int num_calls = 1000;
    
    // Test without caching
    cartesian.enableTransformCaching(false);
    unsigned long start = micros();
    for (int i = 0; i < num_calls; i++) {
        Eigen::Matrix4f T = forward_kinematics(cartesian);
        Eigen::Matrix<float, 6, Eigen::Dynamic> J = cartesian.computeJacobian();
    }
    unsigned long no_cache_time = micros() - start;
    
    // Test with caching
    cartesian.enableTransformCaching(true);
    start = micros();
    for (int i = 0; i < num_calls; i++) {
        Eigen::Matrix4f T = forward_kinematics(cartesian);
        Eigen::Matrix<float, 6, Eigen::Dynamic> J = cartesian.computeJacobian();
    }
    unsigned long cache_time = micros() - start;
    
    Serial.print("Without caching (");
    Serial.print(num_calls);
    Serial.print(" calls): ");
    Serial.print(no_cache_time);
    Serial.println(" us");
    
    Serial.print("With caching (");
    Serial.print(num_calls);
    Serial.print(" calls): ");
    Serial.print(cache_time);
    Serial.println(" us");
    
    Serial.print("Performance improvement: ");
    Serial.print((float)no_cache_time / cache_time);
    Serial.println("x faster");
}

void testJacobianAndVelocity() {
    printSeparator("Jacobian and Velocity");
    
    // Set a specific configuration
    cartesian.setJointPosition(0, 150);  // Z
    cartesian.setJointPosition(1, 200);  // X
    cartesian.setJointPosition(2, 300);  // Y
    
    // Compute Jacobian
    Serial.println("\n--- Jacobian Matrix ---");
    Eigen::Matrix<float, 6, Eigen::Dynamic> jacobian = cartesian.computeJacobian();
    RoboticsUtils::print_matrix(jacobian);
    
    // Test end effector velocity
    Serial.println("\n--- End Effector Velocity ---");
    Eigen::VectorXf jointVelocities(3);
    jointVelocities(0) = 10;  // Z velocity mm/s
    jointVelocities(1) = 20;  // X velocity mm/s
    jointVelocities(2) = 15;  // Y velocity mm/s
    
    Serial.print("Joint velocities: ");
    RoboticsUtils::print_vector(jointVelocities);
    
    Eigen::VectorXf ef_vel = cartesian.computeEndEffectorVelocity(jointVelocities);
    Serial.print("End effector velocity (linear): ");
    Serial.print(ef_vel(0)); Serial.print(", ");
    Serial.print(ef_vel(1)); Serial.print(", ");
    Serial.print(ef_vel(2)); Serial.println(" mm/s");
    Serial.print("End effector velocity (angular): ");
    Serial.print(ef_vel(3)); Serial.print(", ");
    Serial.print(ef_vel(4)); Serial.print(", ");
    Serial.print(ef_vel(5)); Serial.println(" rad/s");
}

void setup() {
    Serial.begin(115200);
    delay(3000);
    
    Serial.println("======================================");
    Serial.println("   CARTESIAN ROBOT - FULL TEST SUITE");
    Serial.println("   Testing All Enhanced Features");
    Serial.println("======================================");
    
    // Run all tests
    testBasicFunctionality();
    testQuaternionRepresentation();
    testWorkspaceAnalysis();
    testSingularityDetection();
    testAnalyticalIK();
    testIKComparison();
    testCachingPerformance();
    testJacobianAndVelocity();
    
    Serial.println("\n======================================");
    Serial.println("        ALL TESTS COMPLETED");
    Serial.println("======================================");
    
    // Set robot to a nice position for interactive use
    cartesian.setJointPosition(0, 150);
    cartesian.setJointPosition(1, 200);
    cartesian.setJointPosition(2, 300);
    
    Serial.println("\nReady for interactive commands.");
    Serial.println("Send coordinates as: X Y Z");
}

void loop() {
    if (Serial.available()) {
        float x, y, z;
    
        // Read a line of data from the serial input
        String input = Serial.readStringUntil('\n');
        input.trim();
    
        // Extract the X, Y, Z values
        if (sscanf(input.c_str(), "%f %f %f", &x, &y, &z) == 3) {
            Serial.println("\n--- New Target Received ---");
            Serial.print("Target: (");
            Serial.print(x); Serial.print(", ");
            Serial.print(y); Serial.print(", ");
            Serial.print(z); Serial.println(")");
            
            // Check reachability
            Eigen::Vector3f targetPos(x, y, z);
            if (!cartesian.isPositionReachable(targetPos)) {
                Serial.println("WARNING: Target may not be reachable!");
                Serial.print("  X range: [0, 400], requested: "); Serial.println(x);
                Serial.print("  Y range: [0, 600], requested: "); Serial.println(y);
                Serial.print("  Z range: [0, 300], requested: "); Serial.println(z);
            }
            
            // Get current configuration
            Eigen::VectorXf current_joints = cartesian.getJointPositions();
            Serial.print("Current position: ");
            RoboticsUtils::print_vector(current_joints);
            
            // Check current manipulability
            float manip = cartesian.computeManipulability();
            Serial.print("Current manipulability: ");
            Serial.println(manip, 6);
            
            Eigen::Matrix4f desiredTransform;
            desiredTransform.setIdentity();
            desiredTransform(0, 3) = x;  // X position
            desiredTransform(1, 3) = y;  // Y position
            desiredTransform(2, 3) = z;  // Z position
    
            // Try analytical IK first (should always work for Cartesian)
            unsigned long start = micros();
            Eigen::VectorXf ik_solution(3);
            bool res = inverse_kinematics(cartesian, desiredTransform, ik_solution, 0.5, 1000);
            unsigned long elapsed = micros() - start;
    
            if (res) {
                Serial.print("IK Solution found in ");
                Serial.print(elapsed);
                Serial.println(" us");
                Serial.print("Joint positions: ");
                RoboticsUtils::print_vector(ik_solution);
                
                // Verify the solution
                Eigen::Matrix4f verify = forward_kinematics(cartesian);
                Eigen::Vector3f result_pos = verify.block<3,1>(0,3);
                float error = (result_pos - targetPos).norm();
                Serial.print("Position error: ");
                Serial.print(error, 6);
                Serial.println(" mm");
                
                // Show end effector pose with quaternion
                Eigen::VectorXf pose_quat = cartesian.getEndEffectorPoseQuaternion();
                Serial.print("End effector quaternion: ");
                Serial.print(pose_quat(3), 4); Serial.print(", ");
                Serial.print(pose_quat(4), 4); Serial.print(", ");
                Serial.print(pose_quat(5), 4); Serial.print(", ");
                Serial.println(pose_quat(6), 4);
                
                // Calculate joint movement
                float joint_movement = (ik_solution - current_joints).norm();
                Serial.print("Total joint movement: ");
                Serial.print(joint_movement);
                Serial.println(" mm");
            } else {
                Serial.println("IK solution not found.");
                Serial.println("This should not happen for a Cartesian robot!");
                Serial.println("Please check joint limits.");
            }
        } else {
            Serial.println("Invalid input. Use the format: X Y Z");
            Serial.println("Example: 200 300 150");
        }
    }
}