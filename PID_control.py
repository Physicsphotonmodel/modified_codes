void Tracking_PID(int l3, int l2, int m, int r2, int r3) {
    double sum = l3 + l2 + m + r2 + r3;

    if (sum == 0) {
        MotorWriting(-100, -100);
        return;
    }

    double w2 = 4;
    double w3 = 8;
    double error = 0;
    
    static double lastError = 0;
    static double integral = 0; 
    
    error = (l3 * (-w3) + l2 * (-w2) + m * (0) + r2 * (w2) + r3 * (w3)) / sum;

    double Kp = 75.0; 
    double Ki = 0.5;  // Integral gain: handles steady-state error
    double Kd = 25.0; 

    // Accumulate the error into the integral term
    integral += error;

    // Prevent integral overshoot by capping the maximum accumulated error
    if (integral > 100) integral = 100;
    else if (integral < -100) integral = -100;
    

    if (abs(error) < 0.5) integral = 0;
    double dError = error - lastError;

    // Calculate PID output correction
    
    double powerCorrection = (Kp * error) + (Ki * integral) + (Kd * dError);
    lastError = error;

    // Apply correction to motor speeds
    int vL = (Tp + powerCorrection);
    int vR = (Tp - powerCorrection);
    
    // Constrain motor values to the valid PWM range [-255, 255]
    if (vL > 255) vL = 255; else if (vL < -255) vL = -255;
    if (vR > 255) vR = 255; else if (vR < -255) vR = -255;

    MotorWriting(vL, vR);
}