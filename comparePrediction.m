function [timesaved,speedslower]=comparePrediction(params)

    input = params;  % 选择第n行的输入数据
   
    [reachtime,speed] = mechanical_armNONN(input);  

    [NNreachtime,NNspeed] = mechanical_armNN(input);  

    timesaved = (reachtime - NNreachtime) / reachtime;

    speedslower = (speed - NNspeed) / speed;
  
end

