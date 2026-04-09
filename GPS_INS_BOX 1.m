clear
close all
clc

%% Initialization
stm = serialport('COM3',921600);                         
nSamples = 60000;              % Number of acquired samples
sr = 100;
xcl = nan(3,nSamples);
gyro = nan(3,nSamples);
t  = nan(3,nSamples);

%% Useful constant
d2r = pi/180;
r2d = 1/d2r;
costG=9.80217887910626;  % Gravity acceleration magnitude in m/s^2

%% Data acqusition and mechanization
flush(stm)
write(stm,'k','char');

contIMU = 1;
contGPS = 1;
while (contIMU <= nSamples)
    data = read(stm,1,'char');
    switch data
        case 'T'
            t(contIMU) = read(stm,1,'single');
        case 'A'
            data = read(stm,3,'int16');
            xcl(:,contIMU) = data*0.000061;
        case 'W'
            data = read(stm,3,'int16');
            gyro(:,contIMU) = data*0.004375;
            contIMU = contIMU + 1;
        case '$'
            nmea = readline(stm);
            app = char(nmea);
            msgNmea = char(split(app,','));
			GpsMeas.Lat=(str2double(msgNmea(3,1:2)) + str2double(msgNmea(3,3:4))/60 + str2double(msgNmea(3,5:end))/3600)*d2r;
            GpsMeas.Lon= (str2double(msgNmea(5,1:3)) + str2double(msgNmea(5,4:5))/60 + str2double(msgNmea(5,6:end))/3600)*d2r;
            GpsMeas.Alt=str2double(app(46:51));
            disp(nmea)
    end
end

disp('End of Initialization')

%% Mechannization example: initialization
nSamples = 60000;                % Number of acquired samples
AVP = zeros(9,nSamples);
AVP(:,1) = [0; 0; 0; 0; 0; 0; GpsMeas.Lat; GpsMeas.Lon; GpsMeas.Alt];

A_med = mean(xcl,2,'omitnan');
AVP(1,1)=0;
AVP(2,1)=atan(A_med(1)/sqrt(A_med(2)^2+A_med(3)^2));
AVP(3,1)=atan2(-A_med(2),-A_med(3));

fuse = insfilterNonholonomic('ReferenceFrame','NED','ReferenceLocation',[GpsMeas.Lat; GpsMeas.Lon; GpsMeas.Alt],'IMUSampleRate',sr);

initState = zeros(16,1);

initState(1:4) = eul2quat(AVP(1:3,1)');
fuse.State = initState;
fuse.StateCovariance = eye(16)*1e-9;
estPos = zeros(nSamples,3);
estOrient = quaternion.ones(nSamples,1);
estVel = zeros(nSamples,3);
fuse.GyroscopeNoise = 9e-5;
fuse.AccelerometerNoise = 9e-4;
fuse.AccelerometerBiasNoise = 8.89e-9;
fuse.GyroscopeBiasNoise = 8.40e-9;
contIMU = 1;
h = waitbar(0,'please wait...');
while contIMU<=nSamples
    data = read(stm,1,'char');
    switch data
        case 'T'
            t(contIMU) = read(stm,1,'single');
        case 'A'
            data = read(stm,3,'int16');
            xcl(:,contIMU) = data*0.000061*costG;
        case 'W'
            data =read(stm,3,'int16');
            gyro(:,contIMU) = data*0.0041375*d2r;
%             tic
            predict(fuse,xcl(:,contIMU)',gyro(:,contIMU)');
%             toc
            [estPos(contIMU,:),estOrient(contIMU,:),estVel(contIMU,:)] = pose(fuse);
            contIMU = contIMU + 1;
        case '$'
            contIMU = contIMU - 1;
            nmea = readline(stm);
            app = char(nmea);
            msgNmea = char(split(app,','));
			GpsMeas.Lat=(str2double(msgNmea(3,1:2)) + str2double(msgNmea(3,3:4))/60 + str2double(msgNmea(3,5:end))/3600)*d2r;
            GpsMeas.Lon= (str2double(msgNmea(5,1:3)) + str2double(msgNmea(5,4:5))/60 + str2double(msgNmea(5,6:end))/3600)*d2r;
            GpsMeas.Alt=str2double(app(46:51));
            fusegps(fuse,[GpsMeas.Lat, GpsMeas.Lon, GpsMeas.Alt],eye(3),unifrnd(-0.03,0.03,1,3),eye(3)*0.01);
            disp(nmea)
            [estPos(contIMU,:),estOrient(contIMU,:),estVel(contIMU,:)] = pose(fuse);
            contIMU = contIMU + 1;
    end
    if mod(contIMU,100) == 0
        waitbar(contIMU/nSamples,h)
    end
end
close(h)
t = linspace(0,(nSamples-1)/sr,nSamples);
plot(t/60,estPos)
xlabel('Time [min]','FontName','Times','FontSize',14);
ylabel('Postion [m]','FontName','Times','Fontsize',14);
set(gca,'FontName','Times','Fontsize',12);
legend('X','Y','Z')

figure
plot(t/60,estVel)


