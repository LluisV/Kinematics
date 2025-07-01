#include <Arduino.h>
#include "DH.h"
#include "Kinematics.h"
#include "RoboticsUtils.h"

// Create SCARA robot with analytical IK support
DH scara(3, RobotType::SCARA);

void printSeparator(const char* title) {
    Serial.println();
    Serial.print("============== ");
    Serial.print(title);
    Serial.println(" ==============");
}

void testBasicFunctionality() {
    printSeparator("Basic SCARA Robot Setup");
    
    // Define the DH parameters of the robot
    scara.setJointParameters(0, 0.0, 150, 0.0, 0.0, JointType::PRISMATIC);  // Joint 0, prismatic (Z)
    scara.setJointParameters(1, 0.0, 0.0, 200, 0.0, JointType::REVOLUTE);   // Joint 1, revolute
    scara.setJointParameters(2, 0.0, 0.0, 200, 2*M_PI, JointType::REVOLUTE); // Joint 2, revolute

    // Set the joint limits
    scara.setJointLimits(0, 0.0, 300);  // Z limit
    scara.setJointLimits(1, -1.5*M_PI, 1.5*M_PI);  // Q1 limit
    scara.setJointLimits(2, -1.5*M_PI, 1.5*M_PI);  // Q2 limit

    // Set the joint initial positions
    scara.setJointPosition(0, 150);  // Z position
    scara.setJointPosition(1, 0);    // Q1 position
    scara.setJointPosition(2, 0);    // Q2 position

    // Forward kinematics
    Serial.println("\n--- Forward Kinematics ---");
    Eigen::Matrix4f fk_result = forward_kinematics(scara);
    RoboticsUtils::print_matrix(fk_result);

    // End effector position (Euler angles)
    Serial.println("\n--- End effector pose (Euler) ---");
    Eigen::VectorXf ef_pos = scara.getEndEffectorPose();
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
    
    // Test at different configurations
    struct Config {
        float z, q1, q2;
        const char* description;
    };
    
    Config configs[] = {
        {150, 0, 0, "Home position"},
        {200, PI/4, PI/4, "Both joints at 45°"},
        {100, -PI/2, PI/2, "Joints opposite"}
    };
    
    for (int i = 0; i < 3; i++) {
        scara.setJointPosition(0, configs[i].z);
        scara.setJointPosition(1, configs[i].q1);
        scara.setJointPosition(2, configs[i].q2);
        
        Serial.print("\n--- ");
        Serial.print(configs[i].description);
        Serial.println(" ---");
        
        Eigen::VectorXf ef_pose_quat = scara.getEndEffectorPoseQuaternion();
        Serial.print("Position: ");
        Serial.print(ef_pose_quat(0), 2); Serial.print(", ");
        Serial.print(ef_pose_quat(1), 2); Serial.print(", ");
        Serial.print(ef_pose_quat(2), 2); Serial.println();
        Serial.print("Quaternion (w,x,y,z): ");
        Serial.print(ef_pose_quat(3), 4); Serial.print(", ");
        Serial.print(ef_pose_quat(4), 4); Serial.print(", ");
        Serial.print(ef_pose_quat(5), 4); Serial.print(", ");
        Serial.print(ef_pose_quat(6), 4); Serial.println();
    }
}

void testWorkspaceAnalysis() {
    printSeparator("Workspace Analysis");
    
    Serial.print("Maximum reach: ");
    Serial.print(scara.getMaxReach());
    Serial.println(" mm");
    Serial.print("Minimum reach: ");
    Serial.print(scara.getMinReach());
    Serial.println(" mm");
    
    // Test various positions in cylindrical coordinates
    struct TestPoint {
        float x, y, z;
        const char* description;
    };
    
    TestPoint points[] = {
        {200, 0, 150, "On +X axis"},
        {0, 200, 150, "On +Y axis"},
        {300, 0, 150, "Near max reach"},
        {400, 0, 150, "At max reach"},
        {500, 0, 150, "Beyond max reach"},
        {282.8, 282.8, 150, "Diagonal at r=400"},
        {100, 100, 50, "Inside workspace"},
        {200, 200, 350, "Z beyond limit"},
        {-200, 0, 150, "On -X axis"},
        {50, 0, 150, "Very close to base"}
    };
    
    Serial.println("\n--- Reachability Tests ---");
    for (int i = 0; i < 10; i++) {
        Eigen::Vector3f pos(points[i].x, points[i].y, points[i].z);
        bool reachable = scara.isPositionReachable(pos);
        float r = sqrt(pos(0)*pos(0) + pos(1)*pos(1));
        
        Serial.print(points[i].description);
        Serial.print(" (r=");
        Serial.print(r, 1);
        Serial.print("): ");
        Serial.println(reachable ? "REACHABLE" : "NOT REACHABLE");
    }
}

void testSingularityDetection() {
    printSeparator("Singularity Detection");
    
    // Test different configurations including singularities
    struct Config {
        float z, q1, q2;
        const char* description;
    };
    
    Config configs[] = {
        {150, 0, 0, "Fully extended (singularity)"},
        {150, PI/2, 0, "Mid position"},
        {150, 0, PI, "Fully folded (singularity)"},
        {150, PI/4, PI/4, "General position"},
        {150, PI/2, -PI/2, "Elbow at 90°"},
        {150, PI/3, PI/3, "Both at 60°"},
        {150, 0.1, 0, "Near singularity"}
    };
    
    for (int i = 0; i < 7; i++) {
        scara.setJointPosition(0, configs[i].z);
        scara.setJointPosition(1, configs[i].q1);
        scara.setJointPosition(2, configs[i].q2);
        
        float manip = scara.computeManipulability();
        bool singular = scara.isNearSingularity(0.1);
        
        // Calculate actual end effector position
        Eigen::VectorXf pose = scara.getEndEffectorPose();
        float r = sqrt(pose(0)*pose(0) + pose(1)*pose(1));
        
        Serial.print(configs[i].description);
        Serial.print(" (r=");
        Serial.print(r, 1);
        Serial.print(") - Manip: ");
        Serial.print(manip, 4);
        Serial.print(", Singular: ");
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
        {200, 200, 150, "Diagonal position"},
        {350, 0, 200, "Extended on X"},
        {0, 350, 100, "Extended on Y"},
        {100, 100, 250, "Close position"},
        {-200, 200, 150, "Second quadrant"},
        {300, 100, 50, "Low position"}
    };
    
    for (int i = 0; i < 6; i++) {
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
        bool reachable = scara.isPositionReachable(targetPos);
        float r = sqrt(targetPos(0)*targetPos(0) + targetPos(1)*targetPos(1));
        
        Serial.print("Target (");
        Serial.print(targetPos(0)); Serial.print(", ");
        Serial.print(targetPos(1)); Serial.print(", ");
        Serial.print(targetPos(2)); Serial.print(") r=");
        Serial.print(r, 1);
        Serial.print(" is ");
        Serial.println(reachable ? "REACHABLE" : "NOT REACHABLE");
        
        if (reachable) {
            // Test analytical IK
            unsigned long start = micros();
            std::vector<Eigen::VectorXf> solutions;
            int num_solutions = inverse_kinematics_analytical(scara, desiredTransform, solutions);
            unsigned long analytical_time = micros() - start;
            
            Serial.print("Analytical IK: ");
            Serial.print(num_solutions);
            Serial.print(" solution(s) in ");
            Serial.print(analytical_time);
            Serial.println(" us");
            
            // Show all solutions
            for (int j = 0; j < num_solutions; j++) {
                Serial.print("  Solution ");
                Serial.print(j + 1);
                Serial.print(": Z=");
                Serial.print(solutions[j](0), 1);
                Serial.print(", Q1=");
                Serial.print(solutions[j](1) * 180/PI, 1);
                Serial.print("°, Q2=");
                Serial.print(solutions[j](2) * 180/PI, 1);
                Serial.println("°");
                
                // Verify solution
                scara.setJointPositions(solutions[j]);
                Eigen::Matrix4f verify = forward_kinematics(scara);
                Eigen::Vector3f result_pos = verify.block<3,1>(0,3);
                float error = (result_pos - targetPos).norm();
                
                // Check manipulability of this solution
                float manip = scara.computeManipulability();
                
                Serial.print("    Error: ");
                Serial.print(error, 4);
                Serial.print(" mm, Manipulability: ");
                Serial.println(manip, 4);
            }
            
            // Select best solution
            if (num_solutions > 1) {
                int best = selectBestIKSolution(scara.getJointPositions(), solutions);
                Serial.print("  Best solution: #");
                Serial.println(best + 1);
            }
        }
    }
}

void testIKComparison() {
    printSeparator("IK Method Comparison");
    
    // Set a target position that has multiple solutions
    Eigen::Matrix4f target;
    target.setIdentity();
    target(0, 3) = 250;  // X
    target(1, 3) = 150;  // Y
    target(2, 3) = 180;  // Z
    
    Serial.print("Target position: (");
    Serial.print(target(0, 3)); Serial.print(", ");
    Serial.print(target(1, 3)); Serial.print(", ");
    Serial.print(target(2, 3)); Serial.println(")");
    
    // Reset to home position
    scara.setJointPosition(0, 150);
    scara.setJointPosition(1, 0);
    scara.setJointPosition(2, 0);
    Eigen::VectorXf initial_config = scara.getJointPositions();
    
    // Analytical IK
    unsigned long start = micros();
    std::vector<Eigen::VectorXf> analytical_sols;
    int num_analytical = inverse_kinematics_analytical(scara, target, analytical_sols);
    unsigned long analytical_time = micros() - start;
    
    // Reset position for fair comparison
    scara.setJointPositions(initial_config);
    
    // Numerical IK
    start = micros();
    Eigen::VectorXf numerical_sol;
    bool numerical_success = inverse_kinematics(scara, target, numerical_sol);
    unsigned long numerical_time = micros() - start;
    
    Serial.println("\n--- Results ---");
    Serial.print("Analytical IK: ");
    Serial.print(num_analytical);
    Serial.print(" solutions, Time: ");
    Serial.print(analytical_time);
    Serial.println(" us");
    
    Serial.print("Numerical IK: ");
    Serial.print(numerical_success ? "SUCCESS" : "FAILED");
    Serial.print(", Time: ");
    Serial.print(numerical_time);
    Serial.println(" us");
    
    if (num_analytical > 0 && numerical_success) {
        Serial.print("Speed improvement: ");
        Serial.print((float)numerical_time / analytical_time);
        Serial.println("x faster");
        
        // Compare numerical solution with closest analytical
        int closest = selectBestIKSolution(numerical_sol, analytical_sols);
        float solution_diff = (analytical_sols[closest] - numerical_sol).norm();
        Serial.print("Solution difference: ");
        Serial.print(solution_diff, 6);
        Serial.println(" rad");
    }
}

void testCachingPerformance() {
    printSeparator("Transform Caching Performance");
    
    const int num_calls = 1000;
    
    // Set a specific configuration
    scara.setJointPosition(0, 150);
    scara.setJointPosition(1, PI/4);
    scara.setJointPosition(2, PI/3);
    
    // Test without caching
    scara.enableTransformCaching(false);
    unsigned long start = micros();
    for (int i = 0; i < num_calls; i++) {
        Eigen::Matrix4f T = forward_kinematics(scara);
        Eigen::Matrix<float, 6, Eigen::Dynamic> J = scara.computeJacobian();
        float m = scara.computeManipulability();
    }
    unsigned long no_cache_time = micros() - start;
    
    // Test with caching
    scara.enableTransformCaching(true);
    start = micros();
    for (int i = 0; i < num_calls; i++) {
        Eigen::Matrix4f T = forward_kinematics(scara);
        Eigen::Matrix<float, 6, Eigen::Dynamic> J = scara.computeJacobian();
        float m = scara.computeManipulability();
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
    
    // Test at different configurations
    struct Config {
        float z, q1, q2;
        const char* description;
    };
    
    Config configs[] = {
        {150, 0, 0, "Extended"},
        {150, PI/4, PI/4, "General position"}
    };
    
    for (int i = 0; i < 2; i++) {
        Serial.print("\n--- ");
        Serial.print(configs[i].description);
        Serial.println(" ---");
        
        scara.setJointPosition(0, configs[i].z);
        scara.setJointPosition(1, configs[i].q1);
        scara.setJointPosition(2, configs[i].q2);
        
        // Compute Jacobian
        Eigen::Matrix<float, 6, Eigen::Dynamic> jacobian = scara.computeJacobian();
        Serial.println("Jacobian (first 3 rows - linear velocity):");
        for (int row = 0; row < 3; row++) {
            for (int col = 0; col < 3; col++) {
                Serial.print(jacobian(row, col), 2);
                Serial.print(" ");
            }
            Serial.println();
        }
        
        // Test end effector velocity
        Eigen::VectorXf jointVelocities(3);
        jointVelocities(0) = 10;   // Z velocity mm/s
        jointVelocities(1) = 0.1;  // Q1 velocity rad/s
        jointVelocities(2) = 0.2;  // Q2 velocity rad/s
        
        Eigen::VectorXf ef_vel = scara.computeEndEffectorVelocity(jointVelocities);
        Serial.print("Joint velocities: [");
        Serial.print(jointVelocities(0)); Serial.print(" mm/s, ");
        Serial.print(jointVelocities(1)); Serial.print(" rad/s, ");
        Serial.print(jointVelocities(2)); Serial.println(" rad/s]");
        
        Serial.print("EE velocity (linear): [");
        Serial.print(ef_vel(0), 2); Serial.print(", ");
        Serial.print(ef_vel(1), 2); Serial.print(", ");
        Serial.print(ef_vel(2), 2); Serial.println("] mm/s");
        
        Serial.print("EE velocity (angular): [");
        Serial.print(ef_vel(3), 2); Serial.print(", ");
        Serial.print(ef_vel(4), 2); Serial.print(", ");
        Serial.print(ef_vel(5), 2); Serial.println("] rad/s");
    }
}

void testMultipleSolutions() {
    printSeparator("Multiple IK Solutions Analysis");
    
    // Target position that definitely has 2 solutions
    Eigen::Matrix4f target;
    target.setIdentity();
    target(0, 3) = 200;  // X
    target(1, 3) = 100;  // Y
    target(2, 3) = 150;  // Z
    
    Serial.print("Target: (");
    Serial.print(target(0, 3)); Serial.print(", ");
    Serial.print(target(1, 3)); Serial.print(", ");
    Serial.print(target(2, 3)); Serial.println(")");
    
    // Get all solutions
    std::vector<Eigen::VectorXf> solutions;
    int num = inverse_kinematics_analytical(scara, target, solutions);
    
    Serial.print("\nFound ");
    Serial.print(num);
    Serial.println(" solutions:");
    
    // Analyze each solution
    for (int i = 0; i < num; i++) {
        Serial.print("\n--- Solution ");
        Serial.print(i + 1);
        Serial.println(" ---");
        
        scara.setJointPositions(solutions[i]);
        
        // Joint values
        Serial.print("Joints: Z=");
        Serial.print(solutions[i](0), 1);
        Serial.print(", Q1=");
        Serial.print(solutions[i](1) * 180/PI, 1);
        Serial.print("°, Q2=");
        Serial.print(solutions[i](2) * 180/PI, 1);
        Serial.println("°");
        
        // Configuration type
        float q2 = solutions[i](2);
        Serial.print("Configuration: ");
        Serial.println(q2 > 0 ? "Elbow UP" : "Elbow DOWN");
        
        // Manipulability
        float manip = scara.computeManipulability();
        Serial.print("Manipulability: ");
        Serial.println(manip, 4);
        
        // Verify
        Eigen::Matrix4f fk = forward_kinematics(scara);
        Eigen::Vector3f pos = fk.block<3,1>(0,3);
        Serial.print("Verified position: (");
        Serial.print(pos(0), 1); Serial.print(", ");
        Serial.print(pos(1), 1); Serial.print(", ");
        Serial.print(pos(2), 1); Serial.println(")");
    }
    
    // Test solution selection from different starting positions
    Serial.println("\n--- Solution Selection ---");
    struct StartConfig {
        float q1, q2;
        const char* name;
    };
    
    StartConfig starts[] = {
        {0, 0, "Home"},
        {PI/2, PI/2, "Bent"},
        {-PI/4, -PI/4, "Negative"}
    };
    
    for (int i = 0; i < 3; i++) {
        Eigen::VectorXf start_joints(3);
        start_joints << 150, starts[i].q1, starts[i].q2;
        
        int best = selectBestIKSolution(start_joints, solutions);
        Serial.print("From ");
        Serial.print(starts[i].name);
        Serial.print(" position: choose solution ");
        Serial.println(best + 1);
    }
}

void setup() {
    Serial.begin(115200);
    delay(3000);
    
    Serial.println("======================================");
    Serial.println("    SCARA ROBOT - FULL TEST SUITE");
    Serial.println("    Testing All Enhanced Features");
    Serial.println("======================================");
    
    // Enable caching for better performance
    scara.enableTransformCaching(true);
    
    // Run all tests
    testBasicFunctionality();
    testQuaternionRepresentation();
    testWorkspaceAnalysis();
    testSingularityDetection();
    testAnalyticalIK();
    testIKComparison();
    testCachingPerformance();
    testJacobianAndVelocity();
    testMultipleSolutions();
    
    Serial.println("\n======================================");
    Serial.println("        ALL TESTS COMPLETED");
    Serial.println("======================================");
    
    // Set robot to a nice position for interactive use
    scara.setJointPosition(0, 150);
    scara.setJointPosition(1, PI/4);
    scara.setJointPosition(2, PI/4);
    
    Serial.println("\nReady for interactive commands.");
    Serial.println("Send coordinates as: X Y Z");
    Serial.println("The system will find the best solution automatically.");
}

void loop() {
    if (Serial.available()) {
        float x, y, z;

        // Read a line of data from serial input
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
            float r = sqrt(x*x + y*y);
            
            Serial.print("Distance from base: ");
            Serial.print(r, 1);
            Serial.println(" mm");
            
            if (!scara.isPositionReachable(targetPos)) {
                Serial.println("WARNING: Target may not be reachable!");
                Serial.print("  R range: [");
                Serial.print(scara.getMinReach(), 1);
                Serial.print(", ");
                Serial.print(scara.getMaxReach(), 1);
                Serial.print("], requested: ");
                Serial.println(r, 1);
                Serial.print("  Z range: [0, 300], requested: ");
                Serial.println(z);
            }
            
            // Get current configuration
            Eigen::VectorXf current_joints = scara.getJointPositions();
            Eigen::VectorXf current_pose = scara.getEndEffectorPose();
            
            Serial.print("Current position: (");
            Serial.print(current_pose(0), 1); Serial.print(", ");
            Serial.print(current_pose(1), 1); Serial.print(", ");
            Serial.print(current_pose(2), 1); Serial.println(")");
            
            // Check current manipulability
            float current_manip = scara.computeManipulability();
            Serial.print("Current manipulability: ");
            Serial.print(current_manip, 4);
            if (scara.isNearSingularity(0.1)) {
                Serial.print(" (NEAR SINGULARITY!)");
            }
            Serial.println();
            
            Eigen::Matrix4f desiredTransform;
            desiredTransform.setIdentity();
            desiredTransform(0, 3) = x;
            desiredTransform(1, 3) = y;
            desiredTransform(2, 3) = z;

            // Try analytical IK first
            unsigned long start = micros();
            std::vector<Eigen::VectorXf> solutions;
            int num_solutions = inverse_kinematics_analytical(scara, desiredTransform, solutions);
            unsigned long analytical_time = micros() - start;
            
            if (num_solutions > 0) {
                Serial.print("\nFound ");
                Serial.print(num_solutions);
                Serial.print(" analytical solution(s) in ");
                Serial.print(analytical_time);
                Serial.println(" us");
                
                // Show all solutions briefly
                for (int i = 0; i < num_solutions; i++) {
                    scara.setJointPositions(solutions[i]);
                    float manip = scara.computeManipulability();
                    
                    Serial.print("  Sol ");
                    Serial.print(i + 1);
                    Serial.print(": Q1=");
                    Serial.print(solutions[i](1) * 180/PI, 1);
                    Serial.print("°, Q2=");
                    Serial.print(solutions[i](2) * 180/PI, 1);
                    Serial.print("°, Manip=");
                    Serial.println(manip, 3);
                }
                
                // Select best solution
                int best = selectBestIKSolution(current_joints, solutions);
                scara.setJointPositions(solutions[best]);
                
                Serial.print("\nSelected solution ");
                Serial.print(best + 1);
                Serial.println(" (closest to current)");
                Serial.print("Final joints: ");
                RoboticsUtils::print_vector(solutions[best]);
                
                // Verify
                Eigen::Matrix4f verify = forward_kinematics(scara);
                Eigen::Vector3f result_pos = verify.block<3,1>(0,3);
                float error = (result_pos - targetPos).norm();
                Serial.print("Position error: ");
                Serial.print(error, 6);
                Serial.println(" mm");
                
                // Check final manipulability
                float final_manip = scara.computeManipulability();
                Serial.print("Final manipulability: ");
                Serial.print(final_manip, 4);
                if (scara.isNearSingularity(0.1)) {
                    Serial.print(" (WARNING: Near singularity!)");
                }
                Serial.println();
                
                // Show quaternion
                Eigen::VectorXf pose_quat = scara.getEndEffectorPoseQuaternion();
                Serial.print("Orientation (quaternion): ");
                Serial.print(pose_quat(3), 4); Serial.print(", ");
                Serial.print(pose_quat(4), 4); Serial.print(", ");
                Serial.print(pose_quat(5), 4); Serial.print(", ");
                Serial.println(pose_quat(6), 4);
                
            } else {
                // Fall back to numerical IK
                Serial.println("\nNo analytical solution, trying numerical...");
                start = micros();
                Eigen::VectorXf ik_solution(3);
                bool res = inverse_kinematics(scara, desiredTransform, ik_solution, 0.5, 1000);
                unsigned long numerical_time = micros() - start;

                if (res) {
                    Serial.print("Numerical IK found solution in ");
                    Serial.print(numerical_time);
                    Serial.println(" us");
                    Serial.print("Solution: ");
                    RoboticsUtils::print_vector(ik_solution);
                } else {
                    Serial.println("IK solution not found.");
                }
            }
        } else {
            Serial.println("Invalid input. Use the format: X Y Z");
            Serial.println("Example: 200 150 100");
            Serial.println("\nCurrent workspace:");
            Serial.print("  R: [");
            Serial.print(scara.getMinReach(), 1);
            Serial.print(", ");
            Serial.print(scara.getMaxReach(), 1);
            Serial.println("] mm");
            Serial.println("  Z: [0, 300] mm");
        }
    }
}