clear
close all
clc

%% Initialization
%%stm = serialport('COM3',921600);
nSamples = 60000;           % Number of acquired samples
sr = 100;

%% Useful constants
d2r = pi/180;
r2d = 1/d2r;
costG=9.80217887910626;   % Gravity acceleration magnitude in m/s^2

load movingDS.mat
%% Mechanization example: Initialization
nSamples = 60000;                % Number of acquired samples

fuse = insfilterNonholonomic('ReferenceFrame','NED','ReferenceLocation',[GpsMeas.Lat, GpsMeas.Lon, GpsMeas.Alt],'IMUSampleRate',sr);

initstate = zeros(16,1);

initstate(1:4) = eul2quat(AVP(1:3,1)');
fuse.State = initstate;
fuse.StateCovariance = eye(16)*1e-9;
estPos = zeros(nSamples,3);
estOrient =quaternion.ones(nSamples,1);
estVel = zeros(nSamples,3);
fuse.GyroscopeNoise = 9e-3;
fuse.AccelerometerNoise =9e-2;
fuse.AccelerometerBiasNoise = 8.89e-9;
fuse.GyroscopeBiasNoise = 8.40e-9;
contIMU = 1;
h = waitbar(0,'please wait...');
while contIMU<=nSamples
    predict(fuse,xcl(:,contIMU)',gyro(:,contIMU)');
    [estPos(contIMU,:),estOrient(contIMU,:),estVel(contIMU,:)] = pose(fuse);
    contIMU = contIMU + 1;
    if mod(contIMU,100) == 0
        waitbar(contIMU/nSamples,h)
        contIMU = contIMU - 1;
        fusegps(fuse,[GpsMeas.Lat, GpsMeas.Lon, GpsMeas.Alt],0.1*eye(3),unifrnd(-0.03,0.03,1,3),eye(3)*0.01);
        [estPos(contIMU,:),estOrient(contIMU,:),estVel(contIMU,:)] = pose(fuse);
        contIMU = contIMU + 1;
    end
end
close(h)
t = linspace(0,(nSamples-1)/sr,nSamples);
plot(t/60,estPos)
xlabel('Time [min]','FontName','Times','FontSize',14);
ylabel('Position [m]','FontName','Times','FontSize',14);
set(gca,'FontName','Times','FontSize',12);
legend('X','Y','Z')

figure
plot(t/60,estVel)
xlabel('Time [min]','FontName','Times','FontSize',14);
ylabel('Velocity [m/s]','FontName','Times','FontSize',14);
set(gca,'FontName','Times','FontSize',12); 
legend('N','E','D')

figure
plot(xcl')

%%ROOT MEAN SQUARE
% nomPos = zeros(60000,3);
% nomVel = zeros(60000,3);
% 
% rmspos = sqrt(((nomPos - estPos).^2)/nSamples);
% rmsvel = sqrt(((nomVel - estVel).^2)/nSamples);

%figure
% plot(rmspos)
% ylabel('RMSE Position[m]','FontName','Times','FontSize',14);
% set(gca,'FontName','Times','FontSize',12);
% legend('X','Y','Z')
% fprintf("ROOT MEAN SQUARE ERROR FOR X IS %d \n",mean(rmspos(:,1)));
% fprintf("ROOT MEAN SQUARE ERROR FOR Y IS %d \n",mean(rmspos(:,2)));
% fprintf("ROOT MEAN SQUARE ERROR FOR Z IS %d \n",mean(rmspos(:,3)));

%figure
% plot(rmsvel)
% ylabel('RMSE Speed [m/s]','FontName','Times','FontSize',14);
% set(gca,'FontName','Times','FontSize',12);
% legend('N','E','D')
% fprintf("ROOT MEAN SQUARE ERROR FOR VeN IS %d \n",mean(rmsvel(:,1)));
% fprintf("ROOT MEAN SQUARE ERROR FOR VeE IS %d \n",mean(rmsvel(:,2)));
% fprintf("ROOT MEAN SQUARE ERROR FOR VeD IS %d \n",mean(rmsvel(:,3)));

figure
Lat = fuse.ReferenceLocation(1) + km2deg(estPos(:,1)/1000); 
Lon = fuse.ReferenceLocation(2) + km2deg(estPos(:,2)/1000);
Alt = fuse.ReferenceLocation(3) + estPos(:,3);
plot (Lat,Lon) 

figure
plot3(estPos(:,1),estPos(:,2),estPos(:,3))
hold
% after filter convergence
plot3(estPos(:,1),estPos(:,2),estPos(:,3),'r.')


