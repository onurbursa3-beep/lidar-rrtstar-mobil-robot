%% =====================================================================
%  2 TEKERLEKLİ MOBİL ROBOT | 360° 2D SANAL LİDAR | RRT* | DİNAMİK ENGEL TESTİ
%  Görünüm (blok harita):
%    koyu gri        = engel / duvar
%    turuncu bloklar = HAREKETLİ engeller (3 adet, haritada dolaşır)
%    açık mavi       = lidarın o an gördüğü alan
%    kırmızı dolu    = o an algılanan engel blokları
%    kırmızı çerçeve = daha önce görülmüş engel blokları
%  Robot haritayı bilmez. Planlayıcı bilinmeyen alanı iyimser olarak boş varsayar,
%  LiDAR engel algıladığında yeniden planlar; gövde çarpışması ayrıca denetlenir (RRT*).
%
%  V9: Önceki başarılı sürüm korunur; güvenlik açıklığı ve yol takibi sınırlı biçimde iyileştirilir.
%  Üç hareketli engel, robotun olası güzergâhını farklı bölgelerde kontrollü
%  olarak keser. Engeller robotun içine girmemek için yakın mesafede yön değiştirir.
%
%  Bu sürümdeki iyileştirmeler:
%   - Sadece robotun önündeki yol (lookAhead) kontrol edilir, art arda 3 ölçümde
%     engelli çıkarsa ve son plandan en az 1.5 sn geçtiyse yeniden planlanır.
%   - Uzun süre görülmeyen "hareketli" engel izleri (hayalet engeller) silinir.
%   - Yol RRT* + kısaltma + yumuşatma ile üretilir, pure pursuit ile takip edilir.
%   - Hız ve açısal hızda ivme sınırı vardır (sarsıntısız hareket).
%   - Sonuçlar yan paneldeki canlı metrik kutusunda gösterilir.
%  Çalıştırmak için: robot_rrt_lidar   (R2019b+, ek toolbox gerekmez)
% =====================================================================
clear; clc; close all;
rng(3);

%% ------------------------- PARAMETRELER ------------------------------
SHOW_TRUE_MAP = false;    % false: robot yalnızca LiDAR ile keşfettiği engelleri görür
USE_DYNAMIC   = true;     % kontrollü hareket eden 3 dinamik engel
SAVE_GIF      = false;    % true: GIF kaydet
GIF_NAME      = 'robot_rrt.gif';
SAVE_VIDEO    = false;    % true: MP4 kaydet
VIDEO_NAME    = 'robot_rrt.mp4';

C.W = 20; C.H = 20;                 % alan [m]
C.res = 0.1;                        % planlama haritası çözünürlüğü [m]
C.N = round(C.W/C.res);
bs = 0.5;                           % görsel blok boyutu [m]
NB = round(C.W/bs);                 % 40 x 40 blok
start = [2 2];  goal = [18 18];  th0 = pi/4;

robotR  = 0.30;                     % robot yarıçapı [m]
safety  = 0.35;                     % ek güvenlik payı [m] (V9: daha geniş açıklık)
C.inflR = robotR + safety;
rI = ceil(C.inflR/C.res);
[kx,ky] = meshgrid(-rI:rI);
C.kernel = double(kx.^2 + ky.^2 <= rI^2);
[C.xc,C.yc] = meshgrid(((1:C.N)-0.5)*C.res);

% Lidar
nBeam = 360; C.lidarMax = 5.0; lidarNoise = 0.01;

% RRT*
C.rrtStep = 0.6; C.rrtIter = 2000; C.extraIter = 400;   % yol bulunduktan sonra ek iyileştirme
C.rewireR = 1.2; C.bias = 0.10; C.W_ = C.W; %#ok<NASGU>

% Harita belleği
C.ghostT = 6;                       % [s] görülmeyen "hareketli" engel izi bu sürede silinir

% Robot dinamiği ve kontrol
dt = 0.1; vMax = 0.42; wMax = 1.2; axleL = 0.4; maxSteps = 6000;
aMax = 0.8;        % doğrusal ivme sınırı [m/s^2]
alphaMax = 2.5;    % açısal ivme sınırı [rad/s^2] (daha yumuşak yön değişimi)
LdMin = 0.80; LdMax = 1.20; % biraz daha kararlı pure-pursuit bakış mesafesi [m]
lookAhead = 3.0;   % yol engel kontrolü: robotun önündeki mesafe [m]
replanCooldown = 25;   % gereksiz sık yeniden planlamayı azalt [adım]
animPause = 0.03;  % kareler arası bekleme [s] (büyütürsen animasyon yavaşlar)
goalTol = 0.25;

% Hareketli engeller: 3 adet 1 m x 1 m blok.
% Birinci engel üst-orta geçişte dikey, diğerleri farklı açık koridorlarda
% yatay/dikey salınım yapar. Sınırlar statik engellerden uzak seçilmiştir.
dyn.speed = 0.28;
dyn.pos = [12.5 14.0; 14.8 9.0; 5.5 7.8];
dyn.vel = [0 -dyn.speed; dyn.speed 0; 0 dyn.speed*0.8];
% [xmin xmax ymin ymax] hareket sınırları
dyn.bounds = [12.5 12.5 11.8 14.0; ...
              14.8 17.2 9.0 9.0; ...
               5.5 5.5 7.8 9.8];
if ~USE_DYNAMIC
    dyn.pos = zeros(0,2); dyn.vel = zeros(0,2); dyn.bounds = zeros(0,4);
end

%% ------------------- GERÇEK HARİTA (robot bilmiyor) -------------------
% Engeller blok koordinatında: [x0 y0 genişlik yükseklik]  (1..40 hücre, 1 hücre = 0.5 m)
blockRects = [ 8  8  3  8;
              16  4  2 10;
              14 22 10  2;
              24 10  2 10;
               6 24  2 10;
              10 30  8  2;
              28 28  2  8;
              30 14  6  2;
              20 32  2  4];
trueBlk = false(NB,NB);
for i = 1:size(blockRects,1)
    r = blockRects(i,:);
    trueBlk(r(2):r(2)+r(4)-1, r(1):r(1)+r(3)-1) = true;
end
trueBlk([1 NB],:) = true;  trueBlk(:,[1 NB]) = true;        % dış duvarlar
kfac = round(bs/C.res);

%% --------------------------- GRAFİK KURULUMU -------------------------
bg = [0.97 0.97 0.98]; fg = [0.15 0.15 0.18];
gray = [0.30 0.30 0.30]; orange = [0.95 0.50 0.10];
blueC = [0.80 0.88 1.00]; redC = [0.85 0.10 0.10];
fig = figure('Color',bg,'Name','RRT* + LiDAR | Güvenli Mesafe ve Kararlı Yol Takibi V9','NumberTitle','off', ...
             'Position',[40 40 1350 740]);
ax = axes('Parent',fig,'Position',[0.03 0.17 0.60 0.77],'Color','w');
hold(ax,'on');

hBlue = patch(ax,NaN,NaN,blueC,'EdgeColor','none');                 % lidar görüş alanı
disc = false(NB,NB);                                                  % keşfedilen bloklar
hImg = image(ax,[bs/2 C.W-bs/2],[bs/2 C.H-bs/2],repmat(reshape(gray,1,1,3),NB,NB,1));
set(hImg,'AlphaData',double(trueBlk));
set(ax,'YDir','normal'); axis(ax,[0 C.W 0 C.H]); axis(ax,'equal'); axis(ax,[0 C.W 0 C.H]);
set(ax,'XColor',fg,'YColor',fg,'Box','on','LineWidth',1.0,'Layer','top');
xlabel(ax,'x [m]','Color',fg); ylabel(ax,'y [m]','Color',fg);

hRedO   = patch(ax,NaN(4,1),NaN(4,1),'w','FaceColor','none','EdgeColor',redC,'LineWidth',1.4);
hRedF   = patch(ax,NaN(4,1),NaN(4,1),redC,'EdgeColor','k','LineWidth',1.0);
hDyn    = patch(ax,NaN(4,1),NaN(4,1),orange,'EdgeColor','k','LineWidth',1.0);
hTree   = plot(ax,NaN,NaN,'-','Color',[0.55 0.45 0.90 0.30],'LineWidth',0.6);
hOld    = plot(ax,NaN,NaN,'--','Color',[1 0.55 0.1],'LineWidth',1.6);
hPath   = plot(ax,NaN,NaN,'-','Color',[0.1 0.7 0.3],'LineWidth',2.4);
hTrail  = plot(ax,NaN,NaN,'-','Color',[0.1 0.35 0.85],'LineWidth',1.8);
hStart  = plot(ax,start(1),start(2),'o','MarkerSize',10,'MarkerFaceColor',[0.3 0.6 1],'MarkerEdgeColor','k','LineWidth',1.2);
hGoal   = plot(ax,goal(1),goal(2),'p','MarkerSize',20,'MarkerFaceColor',[1 0.85 0.1],'MarkerEdgeColor','k','LineWidth',1.2);

pose = [start th0];
S = robotShape(pose,robotR);
pBody = patch(ax,S.body(1,:)',S.body(2,:)',[0.55 0.55 0.58],'EdgeColor','k','LineWidth',1.4);
hHead = plot(ax,S.line(1,:),S.line(2,:),'k-','LineWidth',2);
pSq   = patch(ax,S.sq(1,:)',S.sq(2,:)','k','EdgeColor','k');

lg = legend(ax,[hStart hGoal hPath hOld hTrail hBlue hRedF hRedO hDyn], ...
    {'Başlangıç','Hedef','Aktif yol (RRT*)','Eski yol','İz','Lidar görüş alanı','Anlık algılanan engel','Daha önce görülen engel','Hareketli engeller (3 adet, kontrollü)'}, ...
    'Orientation','horizontal','TextColor',fg,'Color','w','EdgeColor',[0.7 0.7 0.75],'FontSize',9);
lg.NumColumns = 3;
lg.Position = [0.03 0.01 0.60 0.12];

% Polar lidar grafiği
pax = polaraxes('Parent',fig,'Position',[0.67 0.57 0.30 0.36]);
pax.Color = 'w'; pax.ThetaColor = fg; pax.RColor = fg; pax.GridColor = fg; pax.GridAlpha = 0.2;
pax.ThetaZeroLocation = 'top'; pax.RLim = [0 C.lidarMax];
hold(pax,'on');
hPolar = polarplot(pax,0,0,'-','Color',[0.1 0.35 0.85],'LineWidth',1.4);
title(pax,'Lidar taraması (ön = yukarı)','Color',fg,'FontSize',10);

% Canlı metrik kutusu
axm = axes('Parent',fig,'Position',[0.67 0.36 0.30 0.19],'Color','w','XTick',[],'YTick',[], ...
           'Box','on','XColor',[0.7 0.7 0.75],'YColor',[0.7 0.7 0.75],'LineWidth',1.2);
xlim(axm,[0 1]); ylim(axm,[0 1]);
hMet = text(axm,0.04,0.95,'','Units','normalized','VerticalAlignment','top','FontSize',11,'Color',fg);

% Hız grafiği
axv = axes('Parent',fig,'Position',[0.70 0.07 0.27 0.22],'Color','w');
hold(axv,'on'); grid(axv,'on');
set(axv,'XColor',fg,'YColor',fg,'GridColor',fg,'GridAlpha',0.15);
hV  = plot(axv,0,0,'-','Color',[0.1 0.35 0.85],'LineWidth',1.5);
hWz = plot(axv,0,0,'-','Color',[0.85 0.2 0.6],'LineWidth',1.2);
xlabel(axv,'t [s]','Color',fg); title(axv,'v [m/s] ve \omega [rad/s]','Color',fg,'FontSize',10);
legend(axv,{'v','\omega'},'TextColor',fg,'Color','w','EdgeColor',[0.7 0.7 0.75],'Location','northeast');
ylim(axv,[-wMax-0.2 wMax+0.2]);

% Eksen araç çubuklarını gizle (başlıkla çakışmasın)
axList = {ax,pax,axm,axv};
for q = 1:numel(axList)
    try, axList{q}.Toolbar.Visible = 'off'; catch, end %#ok<NOCOM>
    try, disableDefaultInteractivity(axList{q}); catch, end %#ok<NOCOM>
end

if SAVE_VIDEO
    vw = VideoWriter(VIDEO_NAME,'MPEG-4'); vw.FrameRate = 20; open(vw);
end

%% --------------------------- BAŞLANGIÇ PLANI -------------------------
M.known = -ones(C.N,C.N,'int8');               % -1 bilinmiyor, 0 boş, 1 dolu
M.seen  = -inf(C.N,C.N);                       % hücrenin en son görüldüğü an
M.tag   = false(C.N,C.N);                      % "hareketli olabilir" etiketi
dynBlk = dynMask(dyn.pos,bs,NB);
trueBlkNow = trueBlk | dynBlk;
trueOcc = kron(double(trueBlkNow),ones(kfac)) > 0;
[ranges,angles] = lidarScan(pose,trueOcc,C,nBeam,lidarNoise);
M = updateMap(M,pose,ranges,angles,C,0);
[path,nodes,parent,ok] = planFromPose(pose,goal,M.known,C);
set(hTree,'XData',treeXY(nodes,parent,1),'YData',treeXY(nodes,parent,2));
ci = 1;                                         % yol üzerindeki en yakın nokta indeksi
set(hPath,'XData',path(:,1),'YData',path(:,2));
replanCount = 0; blockedCnt = 0; needPlan = false; waitCnt = 0; lastReplan = -1000;
trail = pose(1:2); T = 0; V = 0; Wz = 0; dist = 0; vc = 0; wc = 0;
minClear = inf; collSteps = 0; straight = norm(goal-start);
status = 'Hedefe gidiyor'; done = false;
if ~ok, needPlan = true; status = 'Yol yok: bekleniyor'; end

%% ----------------------------- ANA DÖNGÜ -----------------------------
for k = 1:maxSteps
    tnow = k*dt;

    % 0) Dünyayı güncelle (hareketli engeller)
    [dyn,dynBlk] = stepDyn(dyn,dt,trueBlk,pose(1:2),bs,NB);
    trueBlkNow = trueBlk | dynBlk;
    trueOcc = kron(double(trueBlkNow),ones(kfac)) > 0;

    % 1) Lidar ölçümü ve harita güncelleme
    [ranges,angles] = lidarScan(pose,trueOcc,C,nBeam,lidarNoise);
    M = updateMap(M,pose,ranges,angles,C,tnow);
    ang = pose(3) + angles(:);
    minClear = min(minClear,min(ranges)-robotR);

    % Anlık algılanan engel blokları (görselleştirme için)
    hb = ranges < C.lidarMax-0.1;
    px = pose(1) + (ranges(hb)+0.07).*cos(ang(hb));
    py = pose(2) + (ranges(hb)+0.07).*sin(ang(hb));
    bx = floor(px/bs)+1; by = floor(py/bs)+1;
    vv = bx>=1 & bx<=NB & by>=1 & by<=NB;
    lin = unique(sub2ind([NB NB],by(vv),bx(vv)));
    lin = lin(trueBlkNow(lin));
    curHit = false(NB,NB); curHit(lin) = true;
    disc = (disc | curHit) & trueBlkNow;

    % 2) Robotun önündeki yol engellendi mi? -> yeniden planla
    if ~done && ~needPlan && pathBlocked(pose,path,ci,M.known,C,lookAhead)
        blockedCnt = blockedCnt + 1;
    else
        blockedCnt = 0;
    end
    trigger = (blockedCnt >= 4) && (k - lastReplan > replanCooldown);
    if needPlan
        waitCnt = waitCnt + 1;
        trigger = (mod(waitCnt,10) == 0);          % yol yoksa her 1 sn'de tekrar dene
    end
    if ~done && trigger
        blockedCnt = 0;
        oldPath = path(ci:end,:);
        [newPath,nodes,parent,ok] = planFromPose(pose,goal,M.known,C);
        set(hTree,'XData',treeXY(nodes,parent,1),'YData',treeXY(nodes,parent,2));
        if ok
            replanCount = replanCount + 1; lastReplan = k;
            set(hOld,'XData',oldPath(:,1),'YData',oldPath(:,2));
            path = newPath; path(1,:) = pose(1:2); ci = 1;
            needPlan = false; waitCnt = 0;
            status = 'Engel görüldü: yeniden planlandı';
        else
            needPlan = true;
            status = 'Yol yok: bekleniyor';
            if waitCnt > 600, status = 'YOL BULUNAMADI'; done = true; end   % 60 sn bekleme sınırı
        end
    end
    if ~done && ~needPlan && status(1) == 'E' && k-lastReplan > 30
        status = 'Hedefe gidiyor';
    end

    % 3) Kontrol: pure pursuit + ivme sınırları
    vT = 0; wT = 0;
    if ~done && ~needPlan
        % Yol indeksini yalnızca küçük bir ileri pencerede güncelle.
        % Eski 20 noktalı pencere, seyrek/virajlı yolda birkaç metre ileri
        % sıçrayıp robotun aynı bölgede ileri-geri salınmasına neden olabiliyordu.
        win = ci:min(ci+5,size(path,1));
        [~,r] = min(sum((path(win,:)-pose(1:2)).^2,2));
        ci = max(ci,win(r));                 % yol üzerinde geriye indeksleme yok

        % Sabit nokta sayısı yerine yol boyunca yay uzunluğuna göre hedef seç.
        % Böylece noktalar arası mesafe değişse de gerçek look-ahead korunur.
        LdNow = max(LdMin,min(LdMax,LdMin + 0.8*abs(vc)));
        j = ci; arc = 0;
        while j < size(path,1) && arc < LdNow
            arc = arc + norm(path(j+1,:)-path(j,:));
            j = j + 1;
        end
        dxy = path(j,:) - pose(1:2);
        dTarget = max(norm(dxy),0.05);
        alpha = atan2(sin(atan2(dxy(2),dxy(1))-pose(3)), cos(atan2(dxy(2),dxy(1))-pose(3)));

        % Büyük yön hatasında yerinde dön; normal takipte dönüş arttıkça
        % doğrusal hızı azalt. Bu, viraj dışına taşmayı ve salınımı azaltır.
        if abs(alpha) > pi/2
            vT = 0;
            wT = max(-0.75*wMax,min(0.75*wMax,1.2*alpha));
        else
            vT = vMax * max(0.35,cos(alpha));
            wT = max(-0.80*wMax,min(0.80*wMax,1.6*vT*sin(alpha)/dTarget));
        end
        dGoal = norm(pose(1:2)-goal);
        vT = min(vT,0.1+0.6*dGoal);                                % hedefe yaklaşırken yavaşla
        fm = min(ranges(abs(angles) < pi/6));                      % ön kısım mesafesi
        if fm < 0.40
            vT = 0;                                                % çok yakın: dur
        else
            vT = vT*min(1,max(0.25,(fm-0.30)/0.8));
        end
        if dGoal < goalTol
            vT = 0; wT = 0; done = true; status = 'HEDEFE ULAŞILDI';
        end
    end
    vc = vc + max(-aMax*dt,min(aMax*dt,vT-vc));                    % ivme sınırı
    wc = wc + max(-alphaMax*dt,min(alphaMax*dt,wT-wc));
    if done, vc = 0; wc = 0; end

    % 4) Diferansiyel sürüş kinematiği
    pose(1) = pose(1) + vc*cos(pose(3))*dt;
    pose(2) = pose(2) + vc*sin(pose(3))*dt;
    pose(3) = atan2(sin(pose(3)+wc*dt), cos(pose(3)+wc*dt));
    dist = dist + vc*dt;
    % Gerçek haritada robotun dairesel gövdesiyle doğrudan çarpışma denetimi.
    if robotCollision(pose,trueOcc,C,robotR)
        collSteps = collSteps + 1;
        status = 'ÇARPIŞMA TESPİT EDİLDİ';
        done = true; vc = 0; wc = 0;
    end
    trail(end+1,:) = pose(1:2); %#ok<SAGROW>
    T(end+1) = tnow; V(end+1) = vc; Wz(end+1) = wc; %#ok<SAGROW>
    vR = vc + wc*axleL/2; vL = vc - wc*axleL/2; %#ok<NASGU>   % tekerlek hızları

    if k == maxSteps && ~done, status = 'Zaman aşımı'; done = true; end

    % 5) Çizim
    if mod(k,2) == 0 || done
        S = robotShape(pose,robotR);
        set(pBody,'XData',S.body(1,:)','YData',S.body(2,:)');
        set(hHead,'XData',S.line(1,:),'YData',S.line(2,:));
        set(pSq,'XData',S.sq(1,:)','YData',S.sq(2,:)');
        set(hTrail,'XData',trail(:,1),'YData',trail(:,2));
        set(hPath,'XData',path(ci:end,1),'YData',path(ci:end,2));

        % lidar görüş alanı (mavi çokgen)
        hx = pose(1) + ranges.*cos(ang);  hy = pose(2) + ranges.*sin(ang);
        set(hBlue,'XData',[pose(1); hx; pose(1)],'YData',[pose(2); hy; pose(2)]);

        % engel blokları (statik gri, hareketli turuncu)
        if SHOW_TRUE_MAP, vis = trueBlkNow; else, vis = disc; end
        rgb = repmat(reshape(gray,1,1,3),NB,NB,1);
        for ch = 1:3
            tmp = rgb(:,:,ch); tmp(dynBlk) = orange(ch); rgb(:,:,ch) = tmp;
        end
        set(hImg,'CData',rgb,'AlphaData',double(vis));
        [X,Y] = blockXY(find(curHit));            %#ok<FNDSB>
        set(hRedF,'XData',X,'YData',Y);
        [X,Y] = blockXY(find(disc & ~curHit));    %#ok<FNDSB>
        set(hRedO,'XData',X,'YData',Y);
        if SHOW_TRUE_MAP, dynVis = dynBlk; else, dynVis = dynBlk & curHit; end
        [X,Y] = blockXY(find(dynVis));            %#ok<FNDSB>
        set(hDyn,'XData',X,'YData',Y);

        set(hPolar,'ThetaData',[angles(:); angles(1)],'RData',[ranges(:); ranges(1)]);
        set(hV,'XData',T,'YData',V); set(hWz,'XData',T,'YData',Wz);
        xlim(axv,[0 max(10,T(end))]);

        set(hMet,'String',metricsText(status,tnow,dist,straight,replanCount,minClear,collSteps,done));
        title(ax,sprintf('t = %.1f s   |   %s',tnow,status),'Color',fg,'FontSize',12,'FontWeight','bold');
        drawnow;
        pause(animPause);

        if SAVE_GIF
            fr = getframe(fig); [im,map] = rgb2ind(frame2im(fr),256);
            if k <= 2, imwrite(im,map,GIF_NAME,'gif','LoopCount',inf,'DelayTime',0.05);
            else,      imwrite(im,map,GIF_NAME,'gif','WriteMode','append','DelayTime',0.05); end
        end
        if SAVE_VIDEO, writeVideo(vw,getframe(fig)); end
    end
    if done, break; end
end

%% ------------------------------ SONUÇ ---------------------------------
txt = metricsText(status,k*dt,dist,straight,replanCount,minClear,collSteps,true);
set(hMet,'String',txt);
drawnow;
if SAVE_VIDEO
    for q = 1:20, writeVideo(vw,getframe(fig)); end
    close(vw);
end
fprintf('\n%s\n',txt);

%% ======================== YARDIMCI FONKSİYONLAR =======================
function txt = metricsText(status,t,dist,straight,nReplan,minClear,nColl,final)
    if final, head = ['SONUÇ: ' status]; else, head = 'CANLI METRİKLER'; end
    txt = sprintf(['%s\n' ...
        'Süre: %.1f s\n' ...
        'Kat edilen yol: %.1f m\n' ...
        'Doğru hat: %.1f m  (oran: %.2f)\n' ...
        'Yeniden planlama: %d\n' ...
        'En küçük engel mesafesi: %.2f m\n' ...
        'Çarpışma adımı: %d'], ...
        head,t,dist,straight,dist/max(straight,1e-6),nReplan,minClear,nColl);
end

function [bx,by] = dynIdx(c,bs)
% Engel merkezinden 2x2 bloğun sol-alt hücre indeksi
    bx = round((c(1)-0.5)/bs) + 1;
    by = round((c(2)-0.5)/bs) + 1;
end

function m = dynMask(pos,bs,NB)
% Tüm hareketli engellerin blok maskesi
    m = false(NB,NB);
    for i = 1:size(pos,1)
        [bx,by] = dynIdx(pos(i,:),bs);
        m(by:by+1,bx:bx+1) = true;
    end
end

function ok = dynFree(c,staticBlk,others,robotXY,bs,NB)
% Hareketli engel statik/diğer engellerle çakışmamalı ve robot gövdesine
% aşırı yaklaşmamalı. 1.35 m merkez mesafesi tamponu kullanılır; böylece
% engeller robotun güzergâhına yaklaşabilir ve LiDAR tarafından algılanır.
    [bx,by] = dynIdx(c,bs);
    if bx < 1 || by < 1 || bx+1 > NB || by+1 > NB, ok = false; return; end
    cells = false(NB,NB); cells(by:by+1,bx:bx+1) = true;
    ok = ~any(staticBlk(cells)) && ~any(others(cells)) && norm(c-robotXY) > 1.35;
end

function [dyn,m] = stepDyn(dyn,dt,staticBlk,robotXY,bs,NB)
% Rastgele yön değiştirmek yerine tanımlı koridorlarda ileri-geri hareket.
% Bu sayede engellerin robotun güzergâhıyla karşılaşması tekrarlanabilir.
    n = size(dyn.pos,1);
    for i = 1:n
        b = dyn.bounds(i,:);
        cand = dyn.pos(i,:) + dyn.vel(i,:)*dt;
        % Hareket sınırına ulaşıldığında ilgili eksende yönü ters çevir.
        if cand(1) < b(1) || cand(1) > b(2)
            dyn.vel(i,1) = -dyn.vel(i,1);
            cand = dyn.pos(i,:) + dyn.vel(i,:)*dt;
        end
        if cand(2) < b(3) || cand(2) > b(4)
            dyn.vel(i,2) = -dyn.vel(i,2);
            cand = dyn.pos(i,:) + dyn.vel(i,:)*dt;
        end
        others = dynMask(dyn.pos([1:i-1 i+1:n],:),bs,NB);
        if dynFree(cand,staticBlk,others,robotXY,bs,NB)
            dyn.pos(i,:) = cand;
        else
            % Statik engel/robot yakınlığı varsa yönü tersine çevir.
            dyn.vel(i,:) = -dyn.vel(i,:);
            cand2 = dyn.pos(i,:) + dyn.vel(i,:)*dt;
            if dynFree(cand2,staticBlk,others,robotXY,bs,NB)
                dyn.pos(i,:) = cand2;
            end
        end
    end
    m = dynMask(dyn.pos,bs,NB);
end

function [X,Y] = blockXY(lin)
% Blok indekslerini (40x40, satır = y) kare köşe koordinatlarına çevirir
    bs = 0.5; NB = 40;
    if isempty(lin), X = NaN(4,1); Y = NaN(4,1); return; end
    [r,c] = ind2sub([NB NB],lin(:)');
    x0 = (c-1)*bs; y0 = (r-1)*bs;
    X = [x0; x0+bs; x0+bs; x0];
    Y = [y0; y0; y0+bs; y0+bs];
end

function [ranges,angles] = lidarScan(pose,trueOcc,C,nBeam,noise)
% 360° sanal lidar: ışın örnekleme ile gerçek haritada ilk çarpışmayı bulur
    angles = linspace(-pi,pi,nBeam+1); angles(end) = [];
    angles = angles(:);
    ang = pose(3) + angles;
    d = 0:0.05:C.lidarMax;
    X = pose(1) + cos(ang)*d;  Y = pose(2) + sin(ang)*d;
    ix = floor(X/C.res)+1;     iy = floor(Y/C.res)+1;
    out = ix<1 | ix>C.N | iy<1 | iy>C.N;
    ixc = min(max(ix,1),C.N);  iyc = min(max(iy,1),C.N);
    hit = trueOcc(sub2ind([C.N C.N],iyc,ixc)) | out;
    [anyHit,first] = max(double(hit),[],2);
    ranges = C.lidarMax*ones(nBeam,1);
    h = anyHit > 0;
    dd = d(first(h)); ranges(h) = dd(:);
    ranges = min(C.lidarMax,max(0.05,ranges + noise*randn(nBeam,1)));
end

function M = updateMap(M,pose,ranges,angles,C,t)
% Lidar verisiyle haritayı güncelle:
%  - ışın boyunca boş (eski engel izi silinir, o hücre "hareketli" etiketlenir)
%  - vuruş noktası dolu (boş sanılan yerde belirdiyse "hareketli" etiketlenir)
%  - uzun süre görülmeyen "hareketli" etiketli engel izleri silinir (hayalet engel)
    ang = pose(3) + angles(:);
    d = 0:0.05:C.lidarMax;
    X = pose(1) + cos(ang)*d;  Y = pose(2) + sin(ang)*d;
    ix = floor(X/C.res)+1;     iy = floor(Y/C.res)+1;
    inb = ix>=1 & ix<=C.N & iy>=1 & iy<=C.N;

    ms = (d <= (ranges+0.05)) & inb;                % ışının geçtiği tüm hücreler
    M.seen(sub2ind([C.N C.N],iy(ms),ix(ms))) = t;

    m = (d < (ranges-0.25)) & inb;                  % güvenli boş bölge
    lin = sub2ind([C.N C.N],iy(m),ix(m));
    wasOcc = M.known(lin) == 1;
    M.known(lin) = 0;
    M.tag(lin(wasOcc)) = true;

    hb = ranges < C.lidarMax-0.10;
    hx = pose(1) + ranges(hb).*cos(ang(hb));
    hy = pose(2) + ranges(hb).*sin(ang(hb));
    hix = floor(hx/C.res)+1; hiy = floor(hy/C.res)+1;
    for dx = -1:1
        for dy = -1:1
            jx = hix+dx; jy = hiy+dy;
            ok = jx>=1 & jx<=C.N & jy>=1 & jy<=C.N;
            idx = sub2ind([C.N C.N],jy(ok),jx(ok));
            wasFree = M.known(idx) == 0;
            M.tag(idx(wasFree)) = true;
            M.known(idx) = 1;
        end
    end

    ghost = M.tag & (M.known == 1) & ((t - M.seen) > C.ghostT);
    M.known(ghost) = -1;
    M.tag(ghost) = false;
end

function occ = planOcc(pose,known,C)
% Şişirilmiş doluluk haritası; bilinmeyen hücreler iyimser olarak boş varsayılır.
    occ = conv2(double(known==1),C.kernel,'same') > 0;
    occ(((C.xc-pose(1)).^2 + (C.yc-pose(2)).^2) < 0.45^2) = false;  % robotun etrafını aç
end

function c = segColl(p,q,occ,C)
    L = norm(q-p); n = max(2,ceil(L/0.05)+1);
    t = linspace(0,1,n)';
    P = p + (q-p).*t;
    ix = floor(P(:,1)/C.res)+1; iy = floor(P(:,2)/C.res)+1;
    if any(ix<1 | ix>C.N | iy<1 | iy>C.N), c = true; return; end
    c = any(occ(sub2ind([C.N C.N],iy,ix)));
end

function b = pathBlocked(pose,path,ci,known,C,lookAhead)
% Yolun sadece robotun önündeki lookAhead metrelik kısmını kontrol eder
    occ = planOcc(pose,known,C);
    b = false; acc = 0; prev = pose(1:2);
    for i = ci:size(path,1)
        q = path(i,:);
        if segColl(prev,q,occ,C), b = true; return; end
        acc = acc + norm(q-prev); prev = q;
        if acc > lookAhead, return; end
    end
end

function [path,nodes,parent,ok] = planFromPose(pose,goal,known,C)
% RRT* + kısaltma + yumuşatma
    occ = planOcc(pose,known,C);
    path = pose(1:2); nodes = pose(1:2); parent = 0; ok = false;
    for a = 1:4
        [p,nodes,parent,ok] = rrtStar(pose(1:2),goal,occ,C);
        if ok
            p = shortcut(p,occ,C);
            path = smoothPath(p,occ,C);
            path(1,:) = pose(1:2);
            return;
        end
    end
end

function [path,nodes,parent,ok] = rrtStar(s,g,occ,C)
% RRT*: en iyi ebeveyn seçimi + komşuları yeniden bağlama (rewire)
    maxN = C.rrtIter+2;
    nodes = zeros(maxN,2); parent = zeros(maxN,1); cost = zeros(maxN,1);
    nodes(1,:) = s; cnt = 1; ok = false; path = s;
    gPar = 0; gCost = inf; firstIt = 0;
    for it = 1:C.rrtIter
        if firstIt > 0 && it-firstIt > C.extraIter, break; end
        if rand < C.bias, q = g;
        else, q = [0.5+(C.W-1)*rand, 0.5+(C.H-1)*rand]; end
        [~,i] = min(sum((nodes(1:cnt,:)-q).^2,2));
        v = q - nodes(i,:); L = norm(v);
        if L < 1e-6, continue; end
        new = nodes(i,:) + v/L*min(C.rrtStep,L);
        if segColl(nodes(i,:),new,occ,C), continue; end

        % komşular ve en iyi ebeveyn
        dn = sqrt(sum((nodes(1:cnt,:)-new).^2,2));
        near = find(dn <= C.rewireR);
        cand = cost(near) + dn(near);
        [cand,ord] = sort(cand); near = near(ord);
        best = i; bestC = cost(i) + norm(new-nodes(i,:));
        for m = 1:numel(near)
            if cand(m) >= bestC, break; end
            if ~segColl(nodes(near(m),:),new,occ,C)
                best = near(m); bestC = cand(m); break;
            end
        end
        cnt = cnt+1; nodes(cnt,:) = new; parent(cnt) = best; cost(cnt) = bestC;

        % rewire (döngü oluşmaması için atalara dokunma)
        anc = false(cnt,1); idx = cnt;
        while idx ~= 0, anc(idx) = true; idx = parent(idx); end
        for j = near'
            if anc(j), continue; end
            c = bestC + dn(j);
            if c < cost(j)-1e-9 && ~segColl(new,nodes(j,:),occ,C)
                parent(j) = cnt; cost(j) = c;
                % Ebeveyni değişen düğümün alt ağacındaki maliyetleri de güncelle.
                cost = propagateCosts(nodes,parent,cost,j);
            end
        end

        % hedefe bağlantı
        dg = norm(new-g);
        if dg <= C.rrtStep
            cg = bestC + dg;
            if cg < gCost && ~segColl(new,g,occ,C)
                gCost = cg; gPar = cnt;
                if firstIt == 0, firstIt = it; end
            end
        end
    end
    nodes = nodes(1:cnt,:); parent = parent(1:cnt); cost = cost(1:cnt);

    % Son ağaçta hedefe bağlanabilen düğümleri yeniden değerlendir.
    dgAll = sqrt(sum((nodes-g).^2,2));
    goalCandidates = find(dgAll <= C.rrtStep);
    bestGoalCost = inf; bestGoalParent = 0;
    for q = goalCandidates(:)'
        candidateCost = cost(q) + dgAll(q);
        if candidateCost < bestGoalCost && ~segColl(nodes(q,:),g,occ,C)
            bestGoalCost = candidateCost;
            bestGoalParent = q;
        end
    end
    if bestGoalParent > 0
        ok = true; path = g; idx = bestGoalParent; guard = 0;
        while idx ~= 0 && guard <= cnt
            path = [nodes(idx,:); path]; idx = parent(idx); guard = guard+1; %#ok<AGROW>
        end
    end
end

function cost = propagateCosts(nodes,parent,cost,root)
% Rewiring sonrası root düğümünün tüm alt düğümlerinin birikimli maliyetini günceller.
    stack = root;
    while ~isempty(stack)
        p = stack(end); stack(end) = [];
        children = find(parent == p);
        for c = children(:)'
            cost(c) = cost(p) + norm(nodes(c,:) - nodes(p,:));
            stack(end+1) = c; %#ok<AGROW>
        end
    end
end

function out = shortcut(p,occ,C)
% Gereksiz ara noktaları atan yol kısaltma
    out = p(1,:); i = 1; n = size(p,1);
    while i < n
        j = n;
        while j > i+1 && segColl(p(i,:),p(j,:),occ,C), j = j-1; end
        out(end+1,:) = p(j,:); %#ok<AGROW>
        i = j;
    end
end

function P = smoothPath(p,occ,C)
% Yolu 0.3 m aralıkla sıklaştırır, sonra engele çarpmadan köşeleri yumuşatır
    P = p(1,:);
    for i = 1:size(p,1)-1
        L = norm(p(i+1,:)-p(i,:)); n = max(1,ceil(L/0.3));
        seg = p(i,:) + (p(i+1,:)-p(i,:)).*((1:n)'/n);
        P = [P; seg]; %#ok<AGROW>
    end
    if size(P,1) < 3, return; end
    for it = 1:30
        for i = 2:size(P,1)-1
            tgt = 0.5*(P(i-1,:)+P(i+1,:));
            newp = P(i,:) + 0.5*(tgt-P(i,:));
            if ~segColl(P(i-1,:),newp,occ,C) && ~segColl(newp,P(i+1,:),occ,C)
                P(i,:) = newp;
            end
        end
    end
end

function X = treeXY(nodes,parent,dim)
    i = (2:size(nodes,1))';
    if isempty(i), X = NaN; return; end
    X = [nodes(parent(i),dim) nodes(i,dim) nan(numel(i),1)]';
    X = X(:);
end

function hit = robotCollision(pose,trueOcc,C,robotR)
% Robot gövdesini gerçek doluluk haritasına karşı dairesel ayak iziyle sınar.
    x = pose(1); y = pose(2);
    ix1 = max(1,floor((x-robotR)/C.res)+1);
    ix2 = min(C.N,ceil((x+robotR)/C.res)+1);
    iy1 = max(1,floor((y-robotR)/C.res)+1);
    iy2 = min(C.N,ceil((y+robotR)/C.res)+1);
    if ix1 > ix2 || iy1 > iy2, hit = true; return; end
    [XX,YY] = meshgrid(((ix1:ix2)-0.5)*C.res,((iy1:iy2)-0.5)*C.res);
    footprint = (XX-x).^2 + (YY-y).^2 <= (robotR + C.res*sqrt(2)/2)^2;
    localOcc = trueOcc(iy1:iy2,ix1:ix2);
    hit = any(localOcc(footprint));
end

function S = robotShape(p,R)
% Gri daire gövde + ön yönü gösteren çizgi ve siyah kare
    c = cos(p(3)); s = sin(p(3)); Rm = [c -s; s c]; pos = p(1:2)';
    t = linspace(0,2*pi,36);
    S.body = Rm*[R*cos(t); R*sin(t)] + pos;
    S.line = Rm*[0 R+0.08; 0 0] + pos;
    h = 0.08; cx = R+0.08;
    S.sq = Rm*[cx-h cx+h cx+h cx-h; -h -h h h] + pos;
end