# Study of MPC Controlled EMS for Series Hybrid Vehicle

**Author: S. Kachu**

## Abstract

This paper proposes a Model Predictive Controller (MPC) for the application of the engine operation mode control, to improve SOC tracking which can improve battery ageing and fuel consumption. This controller was built using discretized SOC and engine equations to predict SOC and fuel consumption for the next time step in each engine mode used in a cost function with different weights to study the impact on SOC tracking and fuel consumption. The test is run on a UDDS and highway drive cycle to study the performance of constant power draw and start stops introducing regenerative breaking which the controller has to adapt to. The results are compared to a simple rule based controller and the MPC is found to be more fuel efficient and track the SOC better with a high engine turn on and off frequency. The controller can also have higher fuel efficiency but slightly worse SOC tracking with a more practical implementation.

## I. Introduction

As electric vehicle adoption increases with the development of technology, there are still some concerns that the consumers have when switching over from an ICE, one of which is the range of the vehicle combined with the still developing infrastructure. Battery capacity, for example, can greatly decrease in cold temperatures, the issue is then compounded by requiring the cabin to be heated, consuming more energy in the process. As a result, hybrid vehicles have become a popular choice to benefit from the electrical drivetrain and to maintain the vehicle range.

The HEV drivetrain combines the benefits of an ICE and the efficiency of EVs, providing a good alternative for consumers to switch to from ICE vehicles. There are many types of hybrid vehicles on the market, but the focus of this paper will be the series-hybrid EV, which are also known as the range-extended HEVS. Range extended HEVs have an ICE that acts as a generator, powering the battery [1]. The benefit of this drivetrain is that the engine is completely decoupled from the wheels and only drives the generator, which allows the engine to run at the most efficient operating point, which improves the overall efficiency of the vehicle [1]. The engine does not need to meet the power demands of the road conditions, so it can stay at the operating point, the power is stored in the battery which is used by the motor to meet any high or low power demands.

This type of vehicle can be used fully electric for short daily commutes as they can have up to 130km of all electric range [1], being charged overnight. When the consumer would like to go on longer trips, the engine can turn on to charge the battery. To control the engine, a simple rule-based control is used which dictates that the vehicle run in CD or “charge-discharge” mode which uses the power stored in the battery until a threshold is met. Before completely discharging the battery, the engine will turn on and start to charge the battery to run the vehicle in CS or “charge-sustain mode” [1]. This method of control is very simple and could be sufficient, but there is a possibility of improving the controller with other methods.

An “Model Predictive Controller” (MPC) applied as an EMS, allows for the optimization of many vehicle parameters such as driving comfort, efficiency and SOC [3]. When constraints are built into the MPC and the SOC, speed and fuel consumption is calculated for a single time step [3], the weighted cost function can select the best mode for driving. In the case of this series hybrid, there are four modes: Cranking, Idle, engine on and engine off. The modes will be discussed in the implementation of the hybrid engine in the model. In this paper, an MPC controller will be implemented to control the engine state of a series hybrid vehicle. The impact of the controller on fuel consumption and SOC management will be studied.

## II. Literature Review

MPCs have been used in many applications as they have very good performance when handling non-linear systems with multiple objectives. For example, MPC controller for a series hybrid vehicle was developed to focus on handling the motion control and energy management [3]. In this application, the reference SOC is set to 0.5, with an initial SOC of 0.66, the MPC controller closely followed the reference value. The authors also implemented constraints into the controller to prevent high currents flowing into the battery.

MPCs are highly versatile in how they can be applied in many different environments. An MPC developed for a series hybrid construction vehicle is developed in [6], which was compared to using a rule based and quadratic programming methods. Quadratic programming is exclusively used offline as it is too computationally expensive to use in real-time and is only used to find the ideal performance of a controller.

The versatility of the controller can also be credited to how it can be modified to serve a different purpose. On way to use this controller in HEVS is by using a layered controller that optimizes on different time scales using different vehicle parameters [4]. The top layer controller acts as a supervisor predicting over long-time horizons, while the lower-level controller calculates values in real time [4].

MPCs can also be implemented to control the power delivery for series hybrids with the addition of learning algorithms to recognize driving patterns and forecast them to improve the prediction outcomes of the controller as a result of better predicted speed [5].

One downside of MPC control is that the real-time performance of the controller can be poor when optimizing for many objectives or for an extended time horizon [1]. A single step FCS-MPC will have to calculate the outputs for n inputs and select the best result, but a two step FCS-MPC for the same plant will have to calculate the outputs for n2 inputs and optimize for the best result. The controller is also highly susceptible to model inaccuracies that accumulate over multiple time step prediction horizons.

The performance of the MPC heavily relies on the design of the cost function, as the weight shapes the controller response. Various authors have implemented dynamic weighting factors for MPC controllers which resulted in slight improvement in fuel consumption [4]. The weighting factors can be used to potentially fit the a certain drive cycle, the preferred performance of a user or by a higher-level controller.

Based on past works, there is merit in using the controller to manage the SOC and improve fuel consumption of a series hybrid vehicle, in real time and studying the impact that the cost function weights have on the performance. This can be expanded on by studying the controller’s performance when need to optimize variables beyond fuel consumption and SOC, which there is not much literature on. For example, certain emissions can be minimized. The MPC controller could also be used to combine with external information to influence the reference SOC, such as using GPS data to set the SOC level to lower values, if there are extended down-hill driving conditions, but this is beyond the scope of the paper.

## III. Implementation

### A. Vehicle Model

The vehicle model used for this study is based on a model of the 2015 chevy spark built of assignment 1. The same parameters are used in this study as the one in assignment 2. The weight has been modified to account for a hybrid engine and a generator. No other modification to the model has been made. The vehicle model has been verified against measured vehicle date in the following four drive cycles:

- Passing maneuvers at 6% grade
- UDDS #1, Hwy #1, UDDS #2, US06 #1
- SSS 65 mph until middle deplete, US06 #2
- UDDS #3, Hwy #2, UDDS #4

The measured data compared to the logged data of the vehicle tests showed the following error in energy consumption:
<div align="center">
    
**Table 3.A.1. Assignment 1 Results**
| Drive Cycle | % Difference in Energy Use |
|---|---:|
| 61508010 | -0.87179 |
| 61508013 | -0.97703 |
| 61508014 | 3.8613 |
| 61508015 | -0.97044 |
</div>
This shows that the vehicle model sufficiently simulates closely to the vehicle but is overestimating losses in the motor to compensate for losses elsewhere in the model, which could be the reason for the higher energy use in a case with steady state speed for a large fraction of the drive cycle.
<div align="center">
    
**Table 3.A.2. Vehicle Parameters**
| Parameter | Value | Unit | Source |
|---|---:|---|---|
| g | 9.18 | m/s2 | - |
| Road Grade | 0.06/0 | - | [7] |
| Vehicle Weight | 1370 | kg | [8] |
| Air Density Constant | 1.23 | Kg/m3 | [9] |
| Drag Coefficient | 0.326 | - | [8] |
| Height | 1.626 | m | [8] |
| Width | 1.59 | m | [8] |
| Rolling Resistance 1 | 0.006 | - | [9] |
| Rolling Resistance 2 | 0.00006 | - | [9] |
| Wheel Radius | 0.2921 | m | [6] |
| Wheel Inertia | 1.2 | Kg | [9] |
| Final Drive Ratio | 3.87 | - | [8] |
| Final Drive Inertia | 0.6 | Kg | [9] |
| Motor Inertia | 0.55 | Kg | [9] |
| Coulomb Efficiency | 0.987 | - | [10] |
| ESS Plant Capacity | 55.76 (18.5 Kwh) | Ah | [8] |
| Kp | 1000 | - | - |
| Ki | 20.25 | - | - |
</div>

### B. Hybrid Engine

The hybrid engine model used in this study was added to the plant, by taking speed from the vehicle plant, the operating mode from the control input and predetermined operating points as inputs. The engine plant outputs the engine speed, engine torque and the engine data bus.

<div align="center">
    
**Table 3.B.1. Engine Parameters**
| Parameter | Value | Unit | Source |
|---|---:|---|---|
| Engine Power | 85 | Kwh | [1] |
| Density Diesel | 850 | | [1] |
| Engine Inertia | 0.2 | kg | [1] |
| Starter Torque | 50 | Nm | [1] |
| Accessory Torque | 14 | Nm | [1] |
| Engine Size | 1.8 | L | [1] |
| Max Engine Speed | 6000 | rpm | [1] |
| Static Friction Coeff | -30 | - | [1] |
| Coulomb Friction Coeff | -17.27 | - | [1] |
| Viscous Friction Coeff | -28.99 | - | [1] |
| Air Compression Torque Coeff | -98.63 | - | [1] |
| Accessory Power | 500 | W | [1] |
| Idle Speed | 600 | rpm | [1] |
| Engine Fired Speed | 600 | rpm | [1] |
</div>
The torque and speed of the engine are fed into the generator. The generator has the engine operating points and the battery voltage as inputs. Using the same motor plant as the main traction motor, a current is calculated, and the generator bus signal is also created. The current from the generator is subtracted from the total current leaving the battery, this is because the current from the generator is entering the battery unlike the current drawn from the traction motor and the electrical accessory which draw power from the battery and are added to the block.

The chosen optimal point operating point of the engine is 1700 RPM at 100 Nm. This value is based off the diesel engine fuel consumption rate contour plot presented in [1]. The diesel engine was chosen for this purpose as, they are far more fuel efficient compared to gasoline engines, resulting in better fuel economy [1].

<div align="center">
<table>
<tr>
<td align="center">
<img width="1141" height="746" alt="Figure_1" src="https://github.com/user-attachments/assets/e4c65def-c625-4078-bc3f-37b8d43e603a"/>
    
*Fig. 3.B.1 Engine fuel consumption rate map in (g/Kwh)*
</td>
<td align="center">
<img width="1141" height="746" alt="maxtorque" src="https://github.com/user-attachments/assets/6a5927ec-01ca-4c1f-89df-c8e03bd55f88"/>
    
*Fig. 3.B.2 Max Engine Torque Plot of Diesel Engine*
</td>
</tr>
<tr>
<td align="center">
<img width="1142" height="746" alt="Figure_2" src="https://github.com/user-attachments/assets/d7ea3b0f-7cc6-47b9-a34a-fe01a8c7c082"/>
    
*Fig. 3.B.3 Generator and Inverter Efficiency map*
</td>
<td align="center">

<img width="1126" height="746" alt="untitled1" src="https://github.com/user-attachments/assets/3dbdf401-59ab-4c60-8527-9782270ee4fb"/>
    
*Fig. 3.B.4 Motor and Generator Max Torque*
</td>
</table>
</div>

Since the engine will only operate at the constant operating point, it will decrease the fuel consumption, and the generator will perform well at the selected speed, as the minimum torque limit of the generator is well above the operating point. The same operating point for the motor inverter is only around 90% efficient. One design component that can be explored is modifying the design of the engine or the motor + inverter to have the same, optimal operating point to minimize losses even further.

The engine block takes the operating point to enable the correct operating mode calculation and output the respective torque and speed from the block.

<div align="center">
    <table>
        <tr>
            <td>
                <img width="667" height="462" alt="image" src="https://github.com/user-attachments/assets/4192b60a-b22c-4176-b238-2f62eb854ce8" />
            </td>
            <td>
                <img width="670" height="452" alt="image" src="https://github.com/user-attachments/assets/efe54b12-83b4-4aba-8648-0f089480c00c" />
            </td>
        </tr>
    </table>

*Fig. 3.B.4 Engine Op Mode Calculation Selection*

</div>
The engine contains 4 modes that it can operate in, which are calculated in this block, assigned and output above. The modes implemented are:

- Cranking mode assigned as mode 0
- Idle mode assigned as mode 1
- Off mode assigned as mode 2
- On mode assigned as mode 3
<div align="center">
    <table>
        <tr>
            <td>
                <img width="1000" height="627" alt="image" src="https://github.com/user-attachments/assets/0332c51f-0145-4e52-8601-8a5ca415a389" />
            </td>
            <td>
                <img width="572" height="410" alt="image" src="https://github.com/user-attachments/assets/39617fd5-2a08-45f6-a808-4133a9939a21" />
            </td>
        </tr>
    </table>

*Fig. 3.B.5 Engine Op Inputs and Outputs*

</div>
Each of the engine modes has a separate calculation. The cranking mode block has the cranking enable and cranking enable from the previous time step as input and the engine torque and speed output. The cranking block implements the following equations [1]:
<div align="center">
    
$\tau_{crank} = J_{eng}\frac{d\omega}{dt} + \tau_{acess} + \tau_{cct}$
<br>
$\omega_{eng} = \frac{1}{J_{eng}}\int (\tau_{starter} - \tau_{acess} - \tau_{cct})\,dt$
<br>
$\tau_{cct} = \alpha_1(T)d\cdot\delta(t) + \alpha_2(T)sgn(\omega) + \alpha_3(T)\left(\frac{\omega_{eng}}{\omega_{eng,max}}\right) + \alpha_4(T)\left(\frac{\omega_{eng}}{\omega_{eng,max}}\right)^2$
<br>
</div>
The model required implementing the integrators that were reset by the mode enable. The Dirac function was implemented by only passing the product of α₁(T)*d* to the rest of the function if the speed was below some threshold. The output of this block results in an engine speed that increases until the Engine Fired Speed threshold is met, starting at 0 while outputting a negative torque. The negative torque will get passed as a negative current from the generator into the current sum block; since the current from the generator is subtracted from this block, the negative torque will result in the engine requesting power from the battery to crank the engine.

The engine governor was implemented in the engine model, but caused issues in the controller equation, as a result the choice to output a constant torque and speed was made. The chosen idle operating point is at 600 rpm which will output a maximum torque of 60Nm based on the max torque speed of the engine, this was a relatively efficient point at the lower speeds of the engine. This gets sent as a positive torque that is captured by the motor which sends a positive current into current leaving battery sum block as a negative as the current is flowing into the battery.

The engine off block simple outputs 0 torque and 0 speed.

The engine on block implements the following equations to output the torque and speed at the chosen operating point while accounting for engine losses [1]:
<div align="center">

$\tau_{access}=\frac{P_{access}}{\omega_{eng}}$

$\tau_a=J_{eng}\frac{d\omega}{dt}$

$\tau_{gen'd}=\tau_{demand}+\tau_{access}+\tau_{access}+\tau_a$

$\tau_{gen'd}\leq \max(trq_{eng})=f(\omega)$

</div>
The closed throttle torque is calculated in the same way as in the cranking block. The Pacess is 500W, listed as part of the engine specifications in [1]. The LUT formed from Fig 3.B.2 is used to compare the generated torque to the max torque to select the engine on output torque. The speed is directly passed through.

### C. Fuel Consumption Calculation

The fuel consumption calculation [1] uses the output of the engine efficiency LUT, getting a fuel consumption rate in g/kWh.
<div align="center">

$\frac{L}{100km} = \frac{\int \frac{g}{kW}\frac{VI}{3600}}{\rho\cdot\int v} \tag{7}$
</div>
This calculation is done at the end of the simulation to solve the fuel consumption in L/100km.

### D. Rule Based Controller

The engine requires an operation mode that is passed from the controller through the bus. The basic rule-based controller with the battery and the engine speed uses the following logic:

```text
IF Engine ON Latch
    IF Battery SOC ≥ CD Threshold
        OFF Mode
    ELSE
        ON Mode
ELSE
    IF Battery SOC > CS Threshold
        OFF Mode
    ELSE
        IF Engine Speed < Engine Fired Speed
            Cranking Mode
        ELSE
            ON Mode

Engine ON Latch IF in ON Mode
```

This ensures that the SOC will drop to a certain threshold before the engine turns on and will turn off the engine when a threshold is met. The latch ensures that the engine stays on until the upper limit of the band is reached to avoid constant engine turn on and off at the lower limit. The engine speed is used to ensure the engine cranks before turning on.

### E. Discretized Equations
<div align="center">
    <table>
        <tr>
            <td>
                <img width="980" height="807" alt="image" src="https://github.com/user-attachments/assets/5d2831a2-e301-43f2-9641-9c46b674a7ff" />
            </td>
        </tr>
    </table>

*Fig. 3.E.1 Discretized Equations for Operation Modes*
</div>
The following structure is used to calculate the predicted SOC and fuel consumption to be input in the cost function. These blocks generally take the battery SOC and the current into battery as inputs with vehicle speed and engine speed for the on and idle operation modes. The blocks output the predicted SOC and fuel consumption.

These blocks are all triggered subsystems on a rising edge, which is connected to a clock block, which triggers the subsystem every cycle. This method allows the equation to get an updated state of the vehicle, battery and engine based on the period of the clock. These equations have two changes consistent across all modes. First, only the current into battery state that is an input into the equation is added to the current that is output from the generator in the prediction subsystem. Second, the SOC is normally calculated using the following equation [1]:
<div align="center">

$SOC(t)=SOC(t_i)+\frac{1}{Cap_{Ah}\,3600} \int_{t_1}^{t} I(t)\eta_{bat}(SOC,T,\mathrm{sign}(I(t)))\,dt$
</div>
Here, the initial SOC was replaced with the SOC input into the block, which is updated every trigger of the subsystem. The current flow used to calculate the predicted SOC is the current going into the battery added to the current flowing from the generator based on the engine operation mode.

In the off mode, 0 current is added since the engine is off, the SOC is calculated based off this current value and output. 0 fuel consumption rate is also passed into the output.

In the idle mode, using the engine speed input, the controller outputs the speed and torque of cranking mode if the engine fired speed threshold is not met. If the engine speed is above the threshold, the idle engine speed and torque are output. These values are input into the engine efficiency LUT in Fig. 3.B.1 to get the fuel consumption rate.

In the on-mode prediction, both the cranking and engine on torque and speed values are calculated. Based on the input engine speed, the appropriate torque and speed are fed into the generator to add to the current to calculate soc and find the fuel consumption.

### F. Cost Function

The following is the cost function used to select the mode:
<div align="center">
    
$\min(C_{off},C_{on},C_{idle})$

$C_x=soc_x\alpha_1+fuel_x\alpha_2$

$SOC_x=(ref_{SOC}-SOC(k+1)_x)^2$

$fuel_x=(ref_{fuel}-fuel(k+1)_x)^2$
</div>
where x is the off, on or idle engine mode and α1 and α2 are cost function weights that can help shape the behavior of the controller as desired. Eq. 9 will output 1, 2 or 3 based on which mode has the lowest cost. Before this is fed into the engine, logic is applied for realistic function of the engine. When ON-mode is selected by the MPC controller, the controller first checks if the engine speed is above the threshold, sending a crank command if it is not. If the MPC is sending an idle command, it again ensures the engine is cranked. Off mode is passed if neither of these conditions are true.

## IV. Model Testing

### A. No Controller

<div align="center">
<img width="1130" height="746" alt="nocontroller" src="https://github.com/user-attachments/assets/e76906ff-a805-4583-8564-93a98ebd135d" />
    
*Fig. 4.A.1 SOC without hybrid engine*


</div>
As expected, when the hybrid engine does not turn on, the SOC is not managed well, leading to the battery depleting to dangerously low levels.

### B. Rule Based

<div align="center">
<img width="1130" height="746" alt="rule based" src="https://github.com/user-attachments/assets/7b63674c-d2fd-4b60-b665-d831e02c49e1" />
    
*Fig. 4.B.1 Rule Based Control of SOC with 61 and 59 CD-CS Thresholds*
</div>
With a rule-based controller, the SOC is managed between the band described by the CD-CS thresholds, which verifies the functionality of the controller.

### C. MPC

<div align="center">
<img width="1130" height="746" alt="mpc" src="https://github.com/user-attachments/assets/a0d68521-75e5-4247-abf8-2015cda1c977" />

*Fig. 4.C.1 MPC Control of SOC reference of 60, α1 = 1 and α2 = 0*
</div>
With the MPC controller, the SOC is managed very well, closely to the reference.

<div align="center">
<img width="1153" height="746" alt="enginespeedmpc" src="https://github.com/user-attachments/assets/2d1facd5-6d1c-4e46-8132-b1719155e8f8" />

*Fig. 4.C.2 Engine Speed of MPC Controlled Engine*
</div>

This shows the engine being turned on, off and idled based on the MPC controller. These simulations confirm the hybrid engine and controllers are working as expected. The study will be performed with the SOC starting at the reference level, so less SOC correction will be required. Different parameters will be tested to compare the effect on the SOC error and fuel consumption.

## V. Simulations

The chosen reference value for SOC will be 30 to replicate a practical vehicle operation that is using the battery before turning on the engine.
<div align="center">
<table>
<tr>
<td align="center">
<img width="1130" height="746" alt="Test1_3525" src="https://github.com/user-attachments/assets/92edf8aa-6ad5-47bc-82c9-28ced312a2e4" />
    
*Fig. 5.A.1 Test 1, CD-CS Threshold 35,25*
</td>
<td align="center">
<img width="1153" height="746" alt="Test1_3525_engspd" src="https://github.com/user-attachments/assets/a9f78ea9-93bd-4ff5-8ac1-f03a3e824ec7" />
    
*Fig. 5.A.2 Test 1, Engine Speed*
</td>    
<tr>
<td align="center">
<img width="1130" height="746" alt="test1_3129" src="https://github.com/user-attachments/assets/0a8f0d0a-eae3-4c14-9501-0296f786ee88" />
    
*Fig. 5.A.3 Test 2, CD-CS Threshold 31,29*
</td>
<td align="center">
<img width="1153" height="746" alt="test1_3129_engspd" src="https://github.com/user-attachments/assets/83bca4a3-4626-48d1-aef5-316884eae96f" />
    
*Fig. 5.A.4 Test 2, Engine Speed*
</td>
</tr>
</table>
</div>
Test 1 uses the CD-CS Controller with a CD threshold at 35 and CD threshold of 25. The engine fires only three times but is on for longer to charge the SOC up by 10%. Test 2 uses the same controller but with a narrower band at CD threshold of 31 and a CS threshold of 29. The narrower band results in the engine firing more often for shorter periods.
<div align="center">
<table>
<tr>
<td align="center">
<img width="1130" height="746" alt="Test3_engspeed_2000_0000" src="https://github.com/user-attachments/assets/661a62f4-f439-4e55-b6fd-301701486cf6" />
    
*Fig. 5.A.5 Test 3, MPC α1 = 2000 and α2 = 0*
</td>
<td align="center">
<img width="1153" height="746" alt="Test3_SOC_2000_0005" src="https://github.com/user-attachments/assets/07d35219-9055-4a01-b989-92d97c615f34" />

*Fig. 5.A.6 Test 3, Engine Speed*
</td>
</tr>
<tr>
<td align="center">
<img width="1130" height="746" alt="test4_soc" src="https://github.com/user-attachments/assets/7f5d7cfb-9dea-4312-a5a2-a9a330b24c61" />

*Fig. 5.A.7 Test 4, MPC α1 = 2000 and α2 = 0.05*
        
</td>
<td align="center">
<img width="1153" height="746" alt="test8_engspeed" src="https://github.com/user-attachments/assets/096e57d3-c28d-40f6-9562-ba4ee91cc4c8" />

*Fig. 5.A.8 Test 4, MPC α1 = 2000 and α2 = 0.05*
</td>
</tr>
<tr>
<td align="center">
<img width="1130" height="746" alt="test9_soc" src="https://github.com/user-attachments/assets/d5e6d2ac-42f9-4802-beb9-79b152f40917" />

*Fig. 5.A.9 Test 5, MPC α1 = 2000 and α2 = 0.005*
</td>
<td align="center">
<img width="1153" height="746" alt="test5_endspeed" src="https://github.com/user-attachments/assets/4cd09c86-2bc0-4c56-b7d7-b325eca7706d" />

*Fig. 5.A.10 Test 5, MPC α1 = 2000 and α2 = 0.005*
</td>
</tr>
<tr>
<td align="center">
<img width="1130" height="746" alt="test6_soc" src="https://github.com/user-attachments/assets/9a83ba11-d6eb-4e62-b8a1-c7cab85ccba7" />

*Fig. 5.A.11 Test 6, MPC α1 = 2000 and α2 = 5e-8*
</td>
<td align="center">
<img width="1153" height="746" alt="test6_engspeed" src="https://github.com/user-attachments/assets/a3a6ba15-5114-46c9-b04a-65cc960735b9" />

*Fig. 5.A.12 Test 6, MPC α1 = 2000 and α2 = 5e-8*    
</td>
</tr>
<tr>
<td align="center">
        <img width="1130" height="746" alt="test7_soc" src="https://github.com/user-attachments/assets/cdc74b6a-2f78-4f42-9653-3b0108096b50" />

*Fig. 5.A.13 Test 7, MPC α1 = 4000 and α2 = 0.02*
</td>
<td align="center">
<img width="1153" height="746" alt="test7_engspd" src="https://github.com/user-attachments/assets/a47040ac-fb69-49dd-830f-a5bdaa124042" />

*Fig. 5.A.14 Test 7, MPC α1 = 2000 and α2 = 0.02*
</td>
</tr>
</table>
</div>
<div align="center">
    
**Table 5.A.1 Test Results of CD-CS and MPC Controller at Various Wights**
</div>

| Test | Net Energy Use (kWh) | Cranking Energy Consumed (kWh) | Engine Energy Generated (kWh) | Fuel Consumption (L/100km) | Fuel Consumption Corrected (L/100km) | RMSE SOC |
|---:|---:|---:|---:|---:|---:|---:|
| 1 | -2.4989 | -0.003386 | 6.8922 | 1.5477 | 1.5576 | 10.422 |
| 2 | -1.7215 | -0.011287 | 6.1259 | 1.3796 | 1.3866 | 2.3972 |
| 3 | -1.5444 | -0.16412 | 6.0744 | 1.2547 | 1.2702 | 2.3917 |
| 4 | 1.5113 | -0.043044 | 2.9091 | 0.67592 | 0.668814 | 44.176 |
| 5 | -1.2955 | -0.0755 | 5.7361 | 1.2981 | 1.3069 | 4.9848 |
| 6 | -1.583 | -0.16299 | 6.1117 | 1.267 | 1.2825 | 2.3789 |
| 7 | -1.0113 | -0.0809 | 5.4563 | 1.2387 | 1.2463 | 9.7376 |

The tests above were performed with a clock period of 2. Since the clock block in Simulink is high for the first half of the period, the prediction calculations are triggered every other second, and the prediction horizon is 1 second, the prediction inputs and predictions persist for that time period. If the period is decreased this could further increase the frequency of the engine turn on/off. There is a clear tradeoff between fuel consumption and SOC tracking in the test results as turning off the engine results in lower fuel consumption but worse SOC tracking.

<div align="center">
<table>
<tr>
<td align="center">
<img width="1130" height="746" alt="test 8_soc" src="https://github.com/user-attachments/assets/43470572-c372-41ea-bd89-9f5fd1e19c5f" />
    
*Fig. 5.A.15 Test 8, MPC α1 = 4000 and α2 = 0.02 with period = 1*
</td>
<td align="center">
<img width="1153" height="746" alt="test8_engspeed" src="https://github.com/user-attachments/assets/a3cf89af-3cc8-4623-af30-6792be268f62" />

*Fig. 5.A.16 Test 8, MPC α1 = 4000 and α2 = 0.02 with period 1*
</td>
</tr>
<tr>
<td align="center">
<img width="1130" height="746" alt="test9_soc" src="https://github.com/user-attachments/assets/a123123c-3464-4197-8ef7-d24600a8a6f5" />

*Fig. 5.A.17 Test 9, MPC α1 = 2000 and α2 = 0.0 with period = 1*
</td>
<td align="center">
<img width="1153" height="746" alt="test9_engspeed" src="https://github.com/user-attachments/assets/8550c2c8-b22a-430f-977b-ae25d351ace5" />

*Fig. 5.A.18 Test 9, MPC α1 = 2000 and α2 = 0.00 with period = 1*
</td>
</tr>
<td align="center">
<img width="1130" height="746" alt="Test11_SOC" src="https://github.com/user-attachments/assets/1537094b-93e6-49a1-b937-35a3f2a06752" />

*Fig. 5.A.21 Test 11, MPC α1 = 2000 and α2 = 0.0 with period = 10*
</td>
<td align="center">
<img width="1153" height="746" alt="test11_engspeed" src="https://github.com/user-attachments/assets/9f47550d-52d7-48a0-8371-7cd3b2ce3783" />

*Fig. 5.A.22 Test 11, MPC α1 = 2000 and α2 = 0.0 with period = 10*
</td>
</tr>
</table>
</div>
<div align="center">
    
**Table 5.A.2 Test Results of MPC Controller with Periods 1 and 10**
</div>

| Test | Net Energy Use (kWh) | Cranking Energy Consumed (kWh) | Engine Energy Generated (kWh) | Fuel Consumption (L/100km) | Fuel Consumption Corrected (L/100km) | RMSE SOC |
|---:|---:|---:|---:|---:|---:|---:|
| 8 | -0.96405 | -0.15262 | 5.4586 | 1.2401 | 1.2515 | 9.9135 |
| 9 | -1.5642 | -0.24739 | 6.1539 | 1.3376 | 1.3571 | 1.9642 |
| 10 | -1.0409 | -0.020136 | 5.4432 | 1.235 | 1.2391 | 9.1919 |
| 11 | -1.6627 | -0.03386 | 6.0845 | 1.138 | 1.1468 | 4.129 |
<div align="center">
<img width="355" height="213" alt="image" src="https://github.com/user-attachments/assets/810409c4-0ffd-407a-aef4-6efdf3275ebb" />

*Fig. 5.A.23 Sweep of Periods*
</div>

## VI. Discussion

In the simulations, multiple test cases were compared to the base CD-CS case. The CD-CS case was tested at 2 bands, the narrower band having better fuel consumption and SOC tracking. This is attributed to the engine firing more often, but for a total of less engine run time. For paying the cost of more energy lost to cranking, fuel consumption can be reduced, and SOC tracking can be improved greatly.

Comparing the CD-CS controller in test case 2 to the MPC controller with the weighting factors α_1 = 2000 and α_2 = 0, an improvement in SOC tracking by 0.24% is observed, and fuel consumption is also reduced by 8.4%. The cost again is paid in the cranking energy loss which is increased by a factor of 14.5. This increased energy loss is clear in the engine speed plot in Fig. 5.A.6, as a result the engine rapidly turning on and off, and occasionally idling. The improved fuel consumption from this method can be attributed to the less overshoot of the SOC reference, so the controller is turning on the engine slightly less overall, just at different points leading to the SOC not going high above the reference.

When the weighting factors are modified in test 4, there is a significant decrease in SOC tracking performance, due to the controller picking the engine off mode more than required. Changing the ratio of the weighting factors allows control of this trade off, but when error is low, the fuel consumption is never lower than that of test case 3. In the final test case 7, a 1.8% lower fuel consumption level is achieved with moderate SOC tracking error of 9.7.

Additionally, sweeping the period for prediction horizon resulted in the best fuel economy of 1.1353 at a period of 7 seconds, with an RMSE that has increased to 3.315 for the same weighting factors of test case 3. Although the test cases with a period of 2 have lower RMSE, it might not be practical to turn the engine on and off as frequently as required, in Fig.A.22 the engine turn on and off is far more practical. Using the product of energy generated over fuel consumption value and the difference if fuel consumption proves that this fuel saving is worth paying the cranking cost for as the fuel saved is equivalent to more than the cranking cost.

## V. Conclusion

The MPC controller has improved fuel consumption and SOC tracking over a simple rule-based controller, by better utilizing the engine on time at the cost of some energy loss from cranking the engine on more often than the CD-CS method. Additionally, other optimization objectives can be added to the controller, to shape the behavior making this controller versatile. The performance and practicality of the controller is also improved by slowing the controller down to a controller sample period of 7s, which reduces frequent engine turn on and off. Although, this model did not account of the impact of high current spikes when charging the battery and the effects of the battery ageing with the improved SOC tracking, which can be the next steps to the study.

## References

[1] W. Liu, *Hybrid Electric Vehicle System Modeling and Control*. John Wiley & Sons, 2017.

[2] B. Sampathnarayanan, L. Serrao, S. Onori, G. Rizzoni, and S. Yurkovich, “MODEL PREDICTIVE CONTROL AS AN ENERGY MANAGEMENT STRATEGY FOR HYBRID ELECTRIC VEHICLES.” Accessed: Apr. 08, 2026. [Online]. Available: https://pangea.stanford.edu/ERE/pdf/OnoriPDF/Conferences/12.pdf

[3] H. Wei, G. Li, Y. Lu, H. Zhang, and B. Wang, “Integrated motion control and energy management of series hybrid electric vehicles: A multi-objective MPC approach,” *IFAC-PapersOnLine*, vol. 56, no. 2, pp. 7134–7139, 2023, doi: https://doi.org/10.1016/j.ifacol.2023.10.591.

[4] X. Zhao, G. Huang, K. Lei, X. Huang, Y. Zhuo, and J. Zhao, “Electric Vehicle Model Predictive Control Energy Management Strategy: Theory, Applications, Perspectives and Challenges,” *Energies*, vol. 19, no. 3, p. 740, Jan. 2026, doi: https://doi.org/10.3390/en19030740.

[5] J. Hao, S. Ruan, and W. Wang, “Model Predictive Control Based Energy Management Strategy of Series Hybrid Electric Vehicles Considering Driving Pattern Recognition,” *Electronics*, vol. 12, no. 6, p. 1418, Jan. 2023, doi: https://doi.org/10.3390/electronics12061418.

[6] H. Wang, Y. Huang, A. Khajepour, and Q. Song, “Model predictive control-based energy management strategy for a series hybrid electric tracked vehicle,” *Applied Energy*, vol. 182, pp. 105–114, Nov. 2016, doi: https://doi.org/10.1016/j.apenergy.2016.08.085.

[7] Argonne National Laboratory, 2015, “Downloadable Dynamometer Database (D3)- Test Summary Sheet,” Source. [Online]. Available: https://www.anl.gov/taps/d3-2015-chevrolet-spark-ev

[8] “2015 Chevrolet Spark EV – Specifications and Price.” EVSpecifications. Accessed: Feb. 15, 2026. [Online]. Available: https://www.evspecifications.com/en/model/1e5eb0

[9] J Bauman. 2025. “Standard drive cycles, fuel economy and range, model structure, modeling of: driver, chassis, wheel, final drive.” [PowerPoint slides].

[10] J Bauman. 2025. “Modeling of: batteries, fuel cell.” [PowerPoint slides].
