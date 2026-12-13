This folder contains data from CEA e-bike. 
Datasheet of the e-bike : https://jeanfourche.fr/products/velo-deux-places
The cells in the battery pack are NCA 21700 ZS50T

This the datas you can find in the xlsx files : 
    - current and voltage of the battery 
    - linear and angular acceleration 
    - second per tour for the rear wheel (Tachy 1) and for the cranckset (Tachy 2)
    - Motor and pedal torque (N.m)
    - bike speed (km/h)
    - Assist level 
    - latitude, longitude and elevation from the GPS (degree)

To convert the datas from the Tachy, you need to use this formula : 1/(Tachy_value/1000)*2*pi
To compute the linear speed of the wheel, you need to use this : V = w * Rroue * 3.6 with Rroue = 0.3 m (the wheel are 24 inches) and w is the previous compute value 








