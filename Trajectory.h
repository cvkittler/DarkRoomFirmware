#pragma once

class Trajectory{
  private:
    float A[4] = {0,0,0,0};
    uint32_t t0 = 0;
    uint32_t tf = 0;
    void cubicTraj(float t0, float tf, float q0, float qf, float q0d, float qfd){
        // Serial.println("GEN TRAJECTORY:");
        // Serial.println("t0:\t" + String(t0));
        // Serial.println("tf:\t" + String(tf));
        // Serial.println("p0:\t" + String(q0));
        // Serial.println("pf:\t" + String(qf));
        // Serial.println("v0:\t" + String(q0d));
        // Serial.println("vf:\t" + String(qfd));

        A[0] = -(q0*tf*tf*tf - qf*t0*t0*t0 - 3*q0*t0*tf*tf - q0d*t0*tf*tf*tf + 3*qf*t0*t0*tf + qfd*t0*t0*t0*tf + q0d*t0*t0*tf*tf - qfd*t0*t0*tf*tf)/((t0 - tf)*(t0*t0 - 2*t0*tf + tf*tf));
        A[1] = -(q0d*tf*tf*tf - qfd*t0*t0*t0 + q0d*t0*tf*tf - 2*q0d*t0*t0*tf + 2*qfd*t0*tf*tf - qfd*t0*t0*tf + 6*q0*t0*tf - 6*qf*t0*tf)/((t0 - tf)*(t0*t0 - 2*t0*tf + tf*tf));
        A[2] = (3*q0*t0 + 3*q0*tf - 3*qf*t0 - 3*qf*tf - q0d*t0*t0 + 2*q0d*tf*tf - 2*qfd*t0*t0 + qfd*tf*tf - q0d*t0*tf + qfd*t0*tf)/((t0 - tf)*(t0*t0 - 2*t0*tf + tf*tf));
        A[3] = -(2*q0 - 2*qf - q0d*t0 + q0d*tf - qfd*t0 + qfd*tf)/((t0 - tf)*(t0*t0 - 2*t0*tf + tf*tf));
        // for (int i = 0; i < 4; i++){
        //   Serial.println(A[i],10);
        // }
    }
  public:
    float target_pos = 0;

    /*
    calculate a trajectoy that takes dt time
    */
    void calcTraj(float start_pos, float target_position, float start_vel, float target_vel, uint32_t dt){
      t0 = millis();
      tf = t0 + dt;
      target_pos = target_position;
      cubicTraj(0.0,(float)dt,start_pos,target_pos,start_vel,target_vel);
    }
    
    int32_t trajTargetPos(){
      uint32_t cur_time = (uint32_t)millis();
      if (cur_time > tf){
        return (int32_t)target_pos;
      }
      float t = (float)(cur_time - t0);
      float current_target_pos = (A[0]*1 + A[1]*t + A[2]*t*t + A[3]*t*t*t);
      return (int)current_target_pos;
    }
};