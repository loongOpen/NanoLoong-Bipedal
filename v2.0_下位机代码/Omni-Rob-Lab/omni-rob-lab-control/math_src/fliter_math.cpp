#include "gait_math.h"

void DigitalLPF(float in, float* out, float cutoff_freq, float dt) {
	  float input_reg=in;
    if (cutoff_freq <= 0.0f || dt <= 0.0f) {
        *out = input_reg;
    }
		float lpf_cof;
		int frep=cutoff_freq;
		
		if(cutoff_freq<1)
            lpf_cof=1/(2*F_PI*cutoff_freq);
		else if(cutoff_freq>=1&&cutoff_freq<5)
			lpf_cof=LPF_COF_1t5Hz;
		else if(cutoff_freq>=5&&cutoff_freq<10)
			lpf_cof=LPF_COF_5t10Hz;	
		else if(cutoff_freq>=10&&cutoff_freq<15)
			lpf_cof=LPF_COF_10t15Hz;
		else if(cutoff_freq>=15&&cutoff_freq<20)
			lpf_cof=LPF_COF_15t20Hz;
		else if(cutoff_freq>=20&&cutoff_freq<25)
			lpf_cof=LPF_COF_20t25Hz;
		else if(cutoff_freq>=25&&cutoff_freq<30)
			lpf_cof=LPF_COF_25t30Hz;
		else if(cutoff_freq>=30&&cutoff_freq<50)
			lpf_cof=LPF_COF_30t50Hz;
		else if(cutoff_freq>=50&&cutoff_freq<70)
			lpf_cof=LPF_COF_50t70Hz;
		else if(cutoff_freq>=70&&cutoff_freq<100)
			lpf_cof=LPF_COF_70t100Hz;		
		else
            lpf_cof=1.0f/(2*F_PI*cutoff_freq);
		float rc = lpf_cof;
    float alpha = LIMIT(dt/(dt+rc), 0.0f, 1.0f);
    *out += (input_reg - *out) * alpha;
}


float sign(float x)
{
  if(x>=0)
      return(1);
  if(x<0)
      return(-1);
	else
		  return 0;
}
