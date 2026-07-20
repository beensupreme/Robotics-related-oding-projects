import math 
import matplotlib.pyplot as plt 
 
N = 21
Db = 50.1 
Dr = Db * (N+1)/N  
R = Db/2  
Dg = Dr/(N+1)  
Rr = Dg/2  
E = 1

#if n == 21: E == 0.8, elif n == 41: e == 0.42
  
x_points = [] 
y_points = [] 
 
for i in range(50001): 
    t = (i / 50000) * 2 * math.pi * N 
  
    x = (R * math.cos(t)) - (Rr * math.cos(t + math.atan2(math.sin((1 - N) * t), ((R / (E * N)) - math.cos((1 - N) * t))))) - (E * math.cos(N * t)) 
    y = (-R * math.sin(t)) + (Rr * math.sin(t + math.atan2(math.sin((1 - N) * t), ((R / (E * N)) - math.cos((1 - N) * t))))) + (E * math.sin(N * t)) 
 
    x_points.append(x) 
    y_points.append(y) 
 
plt.plot(x_points, y_points) 
plt.axis('equal') 
plt.show() 