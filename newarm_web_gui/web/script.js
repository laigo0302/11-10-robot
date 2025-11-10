document.addEventListener('DOMContentLoaded', () => {
  // --- 配置区 (无变化) ---
  const defaultRobotIp = window.location.hostname || '192.168.1.10';
  const robot_ip = defaultRobotIp;
  const camera_topic = '/camera/color/image_raw';
  const rosbridge_port = '9090';
  const video_server_port = '8080';

  // --- ROS 连接 (无变化) ---
  let ros = null;
  let reconnectDelayMs = 1000;
  let reconnectTimer = null;
  // 机械臂栈状态与服务句柄
  let armLikelyActive = false; // 点击“启动机械臂”成功后置 true，用于导航前的保护
  let ensuringArmStop = null;  // 防重入Promise
  let srvHomeRef = null;       // /newarm/home（来自 setupNavBridge）
  let srvStopAllRef = null;    // /newarm/stop_all（来自 setupArmStarter）
  let btnStartArmRef = null;   // 启动按钮引用，便于统一更新文案
  const statusText = document.getElementById('status-text');
  const statusLight = document.querySelector('.status-light');

  function setupRosInterfaces(currentRos){
    setupTrajectory(currentRos);
    setupJointStates(currentRos);
    setupGripper(currentRos);
    setupNavBridge(currentRos);
    setupArmStarter(currentRos);
  }

  function connectRos(){
    if (ros) {
      try { ros.close(); } catch(e) {}
      ros = null;
    }
    try {
      ros = new ROSLIB.Ros({ url: `ws://${robot_ip}:${rosbridge_port}` });
    } catch (e) {
      console.error('roslibjs 未加载或构造失败: ', e);
      scheduleReconnect();
      return;
    }
    ros.on('connection', () => {
      statusText.innerText = '已连接';
      statusLight.className = 'status-light connected';
      const cameraStream = document.getElementById('camera-stream');
      cameraStream.src = `http://${robot_ip}:${video_server_port}/stream?topic=${camera_topic}`;
      reconnectDelayMs = 1000;
      if (reconnectTimer) { clearTimeout(reconnectTimer); reconnectTimer = null; }
      setupRosInterfaces(ros);
    });
    ros.on('error', (e) => {
      console.error('rosbridge error', e);
      statusText.innerText = '连接错误';
      statusLight.className = 'status-light error';
    });
    ros.on('close', () => {
      statusText.innerText = '已断开，重连中...';
      statusLight.className = 'status-light';
      scheduleReconnect();
    });
  }

  function scheduleReconnect(){
    if (reconnectTimer) return;
    reconnectTimer = setTimeout(() => {
      reconnectTimer = null;
      reconnectDelayMs = Math.min(5000, reconnectDelayMs + 1000);
      connectRos();
    }, reconnectDelayMs);
  }

  (function ensureVideo(){
    const img = document.getElementById('camera-stream');
    if (img && !img.src) {
      img.src = `http://${robot_ip}:${video_server_port}/stream?topic=${camera_topic}`;
    }
  })();

  // --- 关节控制 (无变化) ---
  let isDragging = new Array(6).fill(false);
  const JOINT_NAMES = ['_joint_1','_joint_2','_joint_3','_joint_4','_joint_5','_joint_6'];
  const JOINT_LIMITS = [
    { min: -3.0, max: 3.0 }, { min: -1.5, max: 0.6 },
    { min: -1.3, max: 1.5 }, { min: -3.0, max: 3.0 },
    { min: -1.7, max: 1.7 }, { min: -2.5, max: 2.5 },
  ];
  const slidersContainer = document.getElementById('joint-sliders');

  JOINT_NAMES.forEach((name, i) => {
    const limit = JOINT_LIMITS[i];
    const controlDiv = document.createElement('div');
    controlDiv.className = 'joint-control';
    controlDiv.innerHTML = `
      <label for="j${i}">${name}</label>
      <input type="range" id="j${i}" min="${limit.min}" max="${limit.max}" value="0" step="0.01">
      <span id="j${i}-value">0.00</span>
    `;
    slidersContainer.appendChild(controlDiv);
    const slider = document.getElementById(`j${i}`);
    slider.addEventListener('input', (e) => {
      document.getElementById(`j${i}-value`).textContent = parseFloat(e.target.value).toFixed(2);
      throttledPublish();
    });
    slider.addEventListener('mousedown', () => { isDragging[i] = true; });
    slider.addEventListener('touchstart', () => { isDragging[i] = true; });
    slider.addEventListener('mouseup', () => { isDragging[i] = false; });
    slider.addEventListener('touchend', () => { isDragging[i] = false; });
    slider.addEventListener('mouseleave', () => { isDragging[i] = false; });
  });

  let trajectoryPub = null;
  let trajActionClient = null; // 不使用 Action，避免 rosbridge 的 ROS1 消息导入报错
  let webStatusPub = null;     // 向 /newarm/auto_target_status 发布前端状态
  let jointStateSub = null;

  function setupTrajectory(currentRos){
    trajectoryPub = new ROSLIB.Topic({ ros: currentRos, name: '/joint_trajectory_controller/joint_trajectory', messageType: 'trajectory_msgs/JointTrajectory' });
    // 仅作状态发布，便于在终端/界面观察前端是否执行了 Home+Stop
    webStatusPub = new ROSLIB.Topic({ ros: currentRos, name: '/newarm/auto_target_status', messageType: 'std_msgs/String' });
    // 不再创建 FollowJointTrajectory ActionClient，避免 rosbridge 在 ROS2 下导入 ROS1 消息报错
    trajActionClient = null;
  }

  function setupJointStates(currentRos){
    if (jointStateSub) {
      try { jointStateSub.unsubscribe(); } catch(e) {}
      jointStateSub = null;
    }
    jointStateSub = new ROSLIB.Topic({ ros: currentRos, name: '/joint_states', messageType: 'sensor_msgs/JointState' });
    
    jointStateSub.subscribe((msg) => {
      (msg.name || []).forEach((n, idx) => {
        const i = JOINT_NAMES.indexOf(n);
        if (i !== -1 && msg.position && msg.position[idx] != null) {
          if (isDragging[i]) {
            return; 
          }
          const realPosition = Number(msg.position[idx]);
          const slider = document.getElementById(`j${i}`);
          if (slider) {
            slider.value = realPosition;
          }
          const valueSpan = document.getElementById(`j${i}-value`);
          if (valueSpan) {
            valueSpan.textContent = realPosition.toFixed(2); 
          }
        }
      });
    });
  }

  // --- 夹爪 (无变化) ---
  let srvOpen = null, srvCloseSmart = null, gripPosSub = null, gripLoadSub = null, gripOkSub = null;
  function setupGripper(currentRos){
    srvOpen = new ROSLIB.Service({ ros: currentRos, name: '/gripper/open', serviceType: 'std_srvs/Trigger' });
    srvCloseSmart = new ROSLIB.Service({ ros: currentRos, name: '/gripper/close_smart', serviceType: 'std_srvs/Trigger' });
    if (gripPosSub) { try { gripPosSub.unsubscribe(); } catch(e) {} }
    if (gripLoadSub) { try { gripLoadSub.unsubscribe(); } catch(e) {} }
    if (gripOkSub) { try { gripOkSub.unsubscribe(); } catch(e) {} }
    gripPosSub = new ROSLIB.Topic({ ros: currentRos, name: '/gripper/position', messageType: 'std_msgs/Int32' });
    gripLoadSub = new ROSLIB.Topic({ ros: currentRos, name: '/gripper/load', messageType: 'std_msgs/Int32' });
    gripOkSub = new ROSLIB.Topic({ ros: currentRos, name: '/gripper/ok', messageType: 'std_msgs/Bool' });
    gripPosSub.subscribe((msg)=>{ const el=document.getElementById('grip-pos'); if(el) el.textContent = msg.data; });
    gripLoadSub.subscribe((msg)=>{ const el=document.getElementById('grip-load'); if(el) el.textContent = msg.data; });
    gripOkSub.subscribe((msg)=>{ const el=document.getElementById('grip-ok'); if(el) el.textContent = msg.data ? 'OK' : '—'; });
  }

  const btnOpen = document.getElementById('btn-grip-open');
  const btnClose = document.getElementById('btn-grip-close');
  function callService(srv){
    if(!srv){ alert('rosbridge未连接或服务未就绪'); return; }
    srv.callService(new ROSLIB.ServiceRequest({}), (res)=>{
      if(!res || !res.success){ alert('操作失败: ' + (res && res.message ? res.message : 'unknown')); }
    }, (err)=>{ console.error(err); alert('服务调用异常'); });
  }
  if (btnOpen) btnOpen.addEventListener('click', ()=> callService(srvOpen));
  if (btnClose) btnClose.addEventListener('click', ()=> callService(srvCloseSmart));

  // 初始连接
  connectRos();

  // --- 关节轨迹（修复：增加 header 和速度信息） ---
  document.getElementById('send-trajectory-btn').addEventListener('click', publishOnce);
  function publishOnce() {
    const positions = JOINT_NAMES.map((_, i) => parseFloat(document.getElementById(`j${i}`).value));
    if (trajectoryPub) {
      const nowSec = Date.now() / 1000.0;
      const traj = new ROSLIB.Message({
        header: {
          stamp: { sec: Math.floor(nowSec), nanosec: Math.floor((nowSec % 1) * 1e9) },
          frame_id: ''
        },
        joint_names: JOINT_NAMES,
        points: [{ 
          positions, 
          velocities: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
          time_from_start: { sec: 1, nanosec: 0 } 
        }]
      });
      trajectoryPub.publish(traj);
      return;
    }
    if (trajActionClient) {
      const goal = new ROSLIB.Goal({
        actionClient: trajActionClient,
        goalMessage: {
          trajectory: {
            header: { stamp: { sec: 0, nanosec: 0 }, frame_id: '' },
            joint_names: JOINT_NAMES,
            points: [{ 
              positions, 
              velocities: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
              time_from_start: { sec: 1, nanosec: 0 } 
            }]
          }
        }
      });
      goal.send();
      return;
    }
    alert('未连接到 rosbridge，或控制器接口未就绪');
  }
  let lastTs = 0;
  function throttledPublish() {
    const now = Date.now();
    if (now - lastTs < 120) return; // ~8Hz
    lastTs = now;
    publishOnce();
  }


  // ======== 导航/遥控 逻辑 (无变化) ========
  let currentLinSpeed = 0.1;
  let currentAngSpeed = 0.1;
  const SPEED_STEP = 0.05;
  const MAX_SPEED = 1.0;
  const MIN_SPEED = 0.05; 
  let keys = {
      'ArrowUp': false,
      'ArrowDown': false,
      'ArrowLeft': false,
      'ArrowRight': false
  };
  let keySendTimer = null; 
  
  let cmdVel = null;
  let odomSub = null, amclSub = null, mapSub = null, navStatusSub = null, scoutStatusSub = null;
  let mapCanvas = null, mapCtx = null, mapOffscreen = null, frameCanvas = null, frameCtx = null;
  let mapInfo = null;
  let baseScale = 1.0, userZoom = 1.0, panX = 0, panY = 0, mapScale = 1.0, mapOffsetX = 0, mapOffsetY = 0, baseOffsetX = 0, baseOffsetY = 0;
  let placingGoal = false, goalStart = null, goalPreview = null;
  let addingWaypoint = false, wpStart = null, wpPreview = null;
  let lastWorldPose = { x: 0, y: 0, yaw: 0 }, latestPose = { x: 0, y: 0, yaw: 0 };
  let sendTimer = null;
  let linVal, angVal, btnNavGoal, btnCancelGoal;
  const ZOOM_MIN = 0.2, ZOOM_MAX = 8.0;

  let waypoints = [];
  let currentTargetWpId = null;
  let patrolTimer = null, patrolIndex = 0, patrolRunning = false, patrolPaused = false;
  let patrolParams = { dist: 0.2, yaw: 0.17, timeout: 120, loop: false, dwell: 1.0, ignoreYaw: false };
  let nav2Succeeded = false, nav2SucceededAt = 0, lastGoalSentAt = 0, ignoreSuccessUntil = 0;

  function updateSpeedDisplay() {
      const linValEl = document.getElementById('lin-val');
      const angValEl = document.getElementById('ang-val');
      if (linValEl) linValEl.textContent = currentLinSpeed.toFixed(2);
      if (angValEl) angValEl.textContent = currentAngSpeed.toFixed(2);
  }

  function publishKeyCommands() {
      let lin = 0;
      let ang = 0;
      
      if (keys.ArrowUp) lin = currentLinSpeed;
      else if (keys.ArrowDown) lin = -currentLinSpeed;

      if (keys.ArrowLeft) ang = currentAngSpeed;
      else if (keys.ArrowRight) ang = -currentAngSpeed;

      sendCmdVel(lin, ang);

      if (!keys.ArrowUp && !keys.ArrowDown && !keys.ArrowLeft && !keys.ArrowRight) {
          if (keySendTimer) {
              clearInterval(keySendTimer);
              keySendTimer = null;
          }
      }
  }
  
  function setupNavBridge(currentRos){
    mapCanvas = document.getElementById('map-canvas');
    if (mapCanvas) {
      mapCtx = mapCanvas.getContext('2d');
      mapCanvas.width = 480; mapCanvas.height = 360;
      mapCtx.fillStyle = '#111'; mapCtx.fillRect(0,0,mapCanvas.width,mapCanvas.height);
      mapCanvas.addEventListener('contextmenu', (e) => e.preventDefault());
      mapCanvas.addEventListener('mousedown', (e) => onMapMouseDown(e));
      mapCanvas.addEventListener('mousemove', (e) => onMapMouseMove(e));
      mapCanvas.addEventListener('mouseup', (e) => onMapMouseUp(e));
      mapCanvas.addEventListener('wheel', (e) => onMapWheel(e), { passive: false });
    }
    
    linVal = document.getElementById('lin-val');
    angVal = document.getElementById('ang-val');
    
    const btnFwd = document.getElementById('forward');
    const btnBack = document.getElementById('backward');
    const btnLeft = document.getElementById('left');
    const btnRight = document.getElementById('right');
    const btnStop = document.getElementById('stop');
    btnNavGoal = document.getElementById('btn-nav-goal');
    btnCancelGoal = document.getElementById('btn-cancel-goal');

    const btnAccel = document.getElementById('btn-accel');
    const btnDecel = document.getElementById('btn-decel');
    
    if (btnAccel) {
        btnAccel.onclick = () => {
            currentLinSpeed = Math.min(MAX_SPEED, (currentLinSpeed * 100 + SPEED_STEP * 100) / 100);
            currentAngSpeed = Math.min(MAX_SPEED, (currentAngSpeed * 100 + SPEED_STEP * 100) / 100);
            updateSpeedDisplay();
        };
    }
    if (btnDecel) {
        btnDecel.onclick = () => {
            currentLinSpeed = Math.max(MIN_SPEED, (currentLinSpeed * 100 - SPEED_STEP * 100) / 100);
            currentAngSpeed = Math.max(MIN_SPEED, (currentAngSpeed * 100 - SPEED_STEP * 100) / 100);
            updateSpeedDisplay();
        };
    }

    updateSpeedDisplay(); 

    if (btnFwd) bindHold(btnFwd, () => sendCmdVel(currentLinSpeed, 0));
    if (btnBack) bindHold(btnBack, () => sendCmdVel(-currentLinSpeed, 0));
    if (btnLeft) bindHold(btnLeft, () => sendCmdVel(0, currentAngSpeed));
    if (btnRight) bindHold(btnRight, () => sendCmdVel(0, -currentAngSpeed));
    
    if (btnStop) btnStop.onclick = () => sendCmdVel(0, 0);
    if (btnNavGoal) btnNavGoal.onclick = () => {
      // 在允许选择导航目标之前，先回Home并停止 arm 栈
      homeAndStopArmIfNeeded().then(()=>{ placingGoal = true; });
    };
    if (btnCancelGoal) btnCancelGoal.onclick = cancelPlacingGoal;

    document.addEventListener('keydown', (e) => {
        if (e.key in keys) {
            e.preventDefault();
            keys[e.key] = true;
            if (!keySendTimer) { 
                publishKeyCommands();
                keySendTimer = setInterval(publishKeyCommands, 100);
            }
        }
        if (e.key === ' ') {
            e.preventDefault();
            keys.ArrowUp = false;
            keys.ArrowDown = false;
            keys.ArrowLeft = false;
            keys.ArrowRight = false;
            if (keySendTimer) {
                clearInterval(keySendTimer);
                keySendTimer = null;
            }
            sendCmdVel(0, 0);
        }
    });
    
    document.addEventListener('keyup', (e) => {
         if (e.key in keys) {
            e.preventDefault();
            keys[e.key] = false;
            if (!keys.ArrowUp && !keys.ArrowDown && !keys.ArrowLeft && !keys.ArrowRight) {
                if (keySendTimer) {
                    clearInterval(keySendTimer);
                    keySendTimer = null;
                }
                sendCmdVel(0, 0);
            }
         }
    });

    // ROS 对象
    cmdVel = new ROSLIB.Topic({ ros: currentRos, name: '/cmd_vel', messageType: 'geometry_msgs/Twist' });
    odomSub = new ROSLIB.Topic({ ros: currentRos, name: '/odometry/filtered', messageType: 'nav_msgs/Odometry' });
    amclSub = new ROSLIB.Topic({ ros: currentRos, name: '/amcl_pose', messageType: 'geometry_msgs/PoseWithCovarianceStamped' });
    mapSub = new ROSLIB.Topic({ ros: currentRos, name: '/map', messageType: 'nav_msgs/OccupancyGrid' });
    navStatusSub = new ROSLIB.Topic({ ros: currentRos, name: '/navigate_to_pose/_action/status', messageType: 'action_msgs/msg/GoalStatusArray' });
    scoutStatusSub = new ROSLIB.Topic({ ros: currentRos, name: '/scout_status', messageType: 'scout_msgs/msg/ScoutStatus' });

    odomSub.subscribe((msg) => {
      if (window.__has_amcl_pose) return;
      const p = msg.pose.pose; const yaw = yawFromQuat(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w);
      updatePose(p.position.x, p.position.y, yaw);
    });
    amclSub.subscribe((msg) => {
      const p = msg.pose.pose; const yaw = yawFromQuat(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w);
      window.__has_amcl_pose = true;
      updatePose(p.position.x, p.position.y, yaw);
    });
    mapSub.subscribe(handleMapRoslib);
    navStatusSub.subscribe(handleNavStatus);
    scoutStatusSub.subscribe(handleScoutStatus);

    // 工作点UI
    const wpName = document.getElementById('wp-name');
    const wpX = document.getElementById('wp-x');
    const wpY = document.getElementById('wp-y');
    const wpYaw = document.getElementById('wp-yaw');
    const wpList = document.getElementById('waypoint-list');
    const addCur = document.getElementById('wp-add-current');
    const addPick = document.getElementById('wp-add-pick');
    const addManual = document.getElementById('wp-add-manual');
    const expBtn = document.getElementById('wp-export');
    const impFile = document.getElementById('wp-import-file');
    const clearBtn = document.getElementById('wp-clear-all');
    const viewReset = document.getElementById('view-reset');
    if (addCur) addCur.onclick = () => addWaypointFromCurrent(wpName, wpList);
    if (addPick) addPick.onclick = () => { addingWaypoint = true; };
    if (addManual) addManual.onclick = () => addWaypointManual(wpName, wpX, wpY, wpYaw, wpList);
    if (expBtn) expBtn.onclick = exportWaypoints;
    if (impFile) impFile.addEventListener('change', importWaypoints);
    if (clearBtn) clearBtn.onclick = () => { if (confirm('确认清空所有工作点？')) { waypoints = []; saveWaypoints(); renderWaypointList(wpList); drawPoseOnMap(lastWorldPose.x, lastWorldPose.y, lastWorldPose.yaw); } };
    if (viewReset) viewReset.onclick = () => { userZoom = 1.0; panX = 0; panY = 0; updateViewTransform(); drawPoseOnMap(lastWorldPose.x, lastWorldPose.y, lastWorldPose.yaw); };
    loadWaypoints(); renderWaypointList(wpList);

    // 自动目标
    const atX = document.getElementById('at-x');
    const atY = document.getElementById('at-y');
    const atZ = document.getElementById('at-z');
    const atStatus = document.getElementById('at-status');
    const atApproach = document.getElementById('at-approach');
    const atSpeed = document.getElementById('at-speed');
    const atTwo = document.getElementById('at-two-stage');
    const atTopic = '/vision/target_pose_base';
    const targetSub = new ROSLIB.Topic({ ros: currentRos, name: atTopic, messageType: 'geometry_msgs/PoseStamped' });
    targetSub.subscribe((msg)=>{
      try{
        const p = msg.pose.position;
        atX && (atX.textContent = Number(p.x).toFixed(3));
        atY && (atY.textContent = Number(p.y).toFixed(3));
        atZ && (atZ.textContent = Number(p.z).toFixed(3));
      }catch(_){ }
    });
    const srvMove = new ROSLIB.Service({ ros: currentRos, name: '/newarm/auto_target_move', serviceType: 'std_srvs/Trigger' });
    const srvHome = new ROSLIB.Service({ ros: currentRos, name: '/newarm/home', serviceType: 'std_srvs/Trigger' });
    srvHomeRef = srvHome; // 暴露给导航前置Home逻辑
    const reqPub = new ROSLIB.Topic({ ros: currentRos, name: '/newarm/auto_target_request', messageType: 'std_msgs/String' });
    
    // Subscribe to status updates from auto_target node
    const statusSub = new ROSLIB.Topic({ ros: currentRos, name: '/newarm/auto_target_status', messageType: 'std_msgs/String' });
    statusSub.subscribe((msg) => {
      if (atStatus && msg.data) {
        atStatus.textContent = msg.data;
        
        // 根据状态消息自动解锁忙碌状态
        const status = msg.data;
        if (status.includes('OK') || status.includes('Failed') || status.includes('完成')) {
          // 任务完成（成功或失败），解锁
          if (typeof autoTargetBusy !== 'undefined') {
            autoTargetBusy = false;
          }
        }
      }
    });
    
    const btnAtStart = document.getElementById('btn-at-start');
    const btnAtHome = document.getElementById('btn-at-home');
    
    // 防重入保护：记录上次任务启动时间和忙碌状态
    let lastAutoTargetCall = 0;
    let autoTargetBusy = false;
    let autoTargetFailCount = 0;  // 连续失败计数
    const AUTO_TARGET_MIN_INTERVAL = 3000;  // 最小间隔3秒（增加到3秒，更安全）
    const AUTO_TARGET_TIMEOUT = 60000;       // 超时60秒
    const MAX_FAIL_BEFORE_WARN = 2;          // 连续失败2次后警告重启
    
    if (btnAtStart) btnAtStart.onclick = () => {
      // 防重入检查
      const now = Date.now();
      if (autoTargetBusy) {
        atStatus && (atStatus.textContent = '任务进行中，请稍后...');
        return;
      }
      if (now - lastAutoTargetCall < AUTO_TARGET_MIN_INTERVAL) {
        const waitSec = Math.ceil((AUTO_TARGET_MIN_INTERVAL - (now - lastAutoTargetCall))/1000);
        atStatus && (atStatus.textContent = '请勿频繁点击，等待' + waitSec + '秒');
        return;
      }
      
      // 【v1.6 修复】移除机械臂状态检查，因为：
      // 1. 后端已有 Busy 检查（v1.5），会拒绝无效请求
      // 2. 状态订阅有延迟，可能误判
      // 3. 如果真的未启动，后端会返回 "MoveIt services unavailable"
      // 保留注释供参考：
      // if (!armLikelyActive) {
      //   atStatus && (atStatus.textContent = '请先开启机械臂');
      //   return;
      // }
      
      const payload = {
        approach: parseFloat(atApproach && atApproach.value || '0.25'),  
        speed: parseFloat(atSpeed && atSpeed.value || '0.2'),
        two_stage: !!(atTwo && atTwo.checked)
      };
      
      try{
        // 标记忙碌状态
        autoTargetBusy = true;
        lastAutoTargetCall = now;
        
        // Publish parameters first
        reqPub.publish(new ROSLIB.Message({ data: JSON.stringify(payload) }));
        
        // Then call service to start
        srvMove.callService(new ROSLIB.ServiceRequest({}), (res)=>{
          // 服务调用成功（但任务可能仍在后台执行）
          if (!res || !res.success) {
            atStatus && (atStatus.textContent = '启动失败: ' + (res && res.message || 'unknown'));
            autoTargetBusy = false;  // 立即解锁
            autoTargetFailCount++;   // 失败计数
          } else {
            autoTargetFailCount = 0;  // 成功则重置计数
          }
          // 如果成功，等待状态话题更新或超时自动解锁
        }, (err)=>{ 
          console.error('Auto target service call error:', err);
          autoTargetFailCount++;  // 失败计数
          
          // 根据连续失败次数给出不同提示
          if (autoTargetFailCount >= MAX_FAIL_BEFORE_WARN) {
            atStatus && (atStatus.textContent = '服务多次失败！节点已崩溃，请点击"停止机械臂"然后重新"开启机械臂"'); 
          } else {
            atStatus && (atStatus.textContent = '服务调用失败（节点可能崩溃，如持续失败请重启机械臂）'); 
          }
          
          autoTargetBusy = false;  // 解锁
        });
        
        atStatus && (atStatus.textContent = '启动中...');
        
        // 超时保护：60秒后自动解锁（允许用户重试）
        setTimeout(() => {
          if (autoTargetBusy) {
            console.warn('Auto target task timeout, force unlock');
            autoTargetBusy = false;
            // 保持当前状态文本，不覆盖可能的成功/失败消息
          }
        }, AUTO_TARGET_TIMEOUT);
        
      }catch(e){ 
        console.error('Auto target request exception:', e);
        atStatus && (atStatus.textContent = '请求异常: ' + e.message); 
        autoTargetBusy = false;
      }
    };
    
    // 修复："回零"按钮改为直接发送轨迹，不依赖 /newarm/home 服务
    // 原因：该服务仅在机械臂栈启动后才存在，导致未启动时调用失败
    if (btnAtHome) btnAtHome.onclick = () => {
      // 检查是否有轨迹发布器
      if (!trajectoryPub) {
        atStatus && (atStatus.textContent = '轨迹发布器未就绪，请稍后重试');
        return;
      }
      
      try {
        // 使用与"回Home"按钮相同的轨迹方式
        const goal = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        const duration = { sec: 4, nanosec: 0 };
        const nowSec = Date.now() / 1000.0;
        
        const msg = new ROSLIB.Message({
          header: {
            stamp: { sec: Math.floor(nowSec), nanosec: Math.floor((nowSec % 1) * 1e9) },
            frame_id: ''
          },
          joint_names: JOINT_NAMES,
          points: [{ 
            positions: goal, 
            velocities: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            time_from_start: duration 
          }]
        });
        
        trajectoryPub.publish(msg);
        atStatus && (atStatus.textContent = '回零中... (4秒)');
        
        // 4秒后更新状态
        setTimeout(() => {
          atStatus && (atStatus.textContent = '回零完成');
        }, 4500);
        
      } catch(e) { 
        console.error('Home trajectory publish exception:', e);
        atStatus && (atStatus.textContent = '轨迹发送失败: ' + e.message); 
      }
    };
  }

  // 启动/停止按钮逻辑（支持双向切换）
  function setupArmStarter(currentRos){
    const btn = document.getElementById('btn-start-arm');
    if (!btn) return;
    btnStartArmRef = btn;
    const srvStart = new ROSLIB.Service({ ros: currentRos, name: '/newarm/start_all', serviceType: 'std_srvs/Trigger' });
    // 停止服务
    const srvStop = new ROSLIB.Service({ ros: currentRos, name: '/newarm/stop_all', serviceType: 'std_srvs/Trigger' });
    srvStopAllRef = srvStop;
    // 订阅后端运行状态并实时刷新按钮
    const armStatusSub = new ROSLIB.Topic({ ros: currentRos, name: '/newarm/arm_stack_running', messageType: 'std_msgs/Bool' });
    armStatusSub.subscribe((msg)=>{
      armLikelyActive = !!(msg && msg.data);
      applyArmUi();
    });

    function applyArmUi(){
      if (!btnStartArmRef) return;
      if (armLikelyActive){
        btnStartArmRef.textContent = '停止机械臂';
        btnStartArmRef.classList.add('secondary');
        btnStartArmRef.disabled = false;
      } else {
        btnStartArmRef.textContent = '开启机械臂';
        btnStartArmRef.classList.remove('secondary');
        btnStartArmRef.disabled = false;
      }
    }
    
    // 封装停止流程：先Home再Stop（与导航前置逻辑复用相同流程）
    function executeArmStop(){
      return new Promise((resolve)=>{
        btn.textContent = '正在停止...';
        btn.disabled = true;
        
        // 使用固定轨迹方式回 Home
        const GOAL = [0.0, 0.5, -1.3, 0.0, 0.0, 0.0];
        const DURATION = { sec: 4, nanosec: 0 };
        const WAIT_MS = 4500;

        const finish = () => {
          try{ if (webStatusPub) webStatusPub.publish(new ROSLIB.Message({ data: 'Web: calling /newarm/stop_all (from stop button)' })); }catch(_){ }
          srvStop.callService(new ROSLIB.ServiceRequest({}), (res)=>{ 
            armLikelyActive = false; 
            applyArmUi();
            if (res && res.success) {
              console.log('机械臂已安全停止');
            } else {
              console.warn('停止服务返回失败，但已尝试');
            }
            resolve(); 
          }, (err)=>{ 
            console.error('停止服务调用异常:', err);
            armLikelyActive = false; 
            applyArmUi();
            resolve(); 
          });
        };

        try {
          // 1) 发送Home轨迹（必须包含 header 和速度信息）
          let pub = trajectoryPub;
          if (!pub) pub = new ROSLIB.Topic({ ros: currentRos, name: '/joint_trajectory_controller/joint_trajectory', messageType: 'trajectory_msgs/JointTrajectory' });
          
          // 构造完整的轨迹消息
          const nowSec = Date.now() / 1000.0;
          const traj = new ROSLIB.Message({ 
            header: {
              stamp: { sec: Math.floor(nowSec), nanosec: Math.floor((nowSec % 1) * 1e9) },
              frame_id: ''
            },
            joint_names: JOINT_NAMES, 
            points: [
              { 
                positions: GOAL, 
                velocities: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],  // 终点速度为0
                time_from_start: DURATION 
              }
            ] 
          });
          
          try{ if (webStatusPub) webStatusPub.publish(new ROSLIB.Message({ data: 'Web: publish Home trajectory (from stop button)' })); }catch(_){ }
          pub.publish(traj);
          // 2) 固定时延后停止
          setTimeout(finish, WAIT_MS);
        } catch(_) {
          finish();
        }
      });
    }
    
    btn.addEventListener('click', () => {
      if (armLikelyActive) {
        // 当前已启动 → 执行停止流程（Home + Stop）
        executeArmStop();
      } else {
        // 当前未启动 → 执行启动流程
        btn.textContent = '正在启动...';
        btn.disabled = true;
        btn.classList.remove('secondary'); 
        // 乐观标记为已激活，避免用户立即点击导航导致前置Home被跳过
        armLikelyActive = true;

        srvStart.callService(new ROSLIB.ServiceRequest({}), (res) => {
          armLikelyActive = !!(res && res.success);
          applyArmUi();
          if (!res || !res.success) {
            console.error('启动失败:', res ? res.message : 'unknown');
          }
        }, (err) => {
          console.error('Arm start service call failed:', err);
          armLikelyActive = false;
          applyArmUi();
        });
      }
    });
  }

  // --- 导航前置：若机械臂处于激活状态，先回Home并停止所有由 arm_stack_starter 启动的进程 ---
  function homeAndStopArmIfNeeded(){
    // 修复：仅在机械臂已启动时才执行回Home与停止逻辑
    if (!ros) return Promise.resolve();
    if (!armLikelyActive) return Promise.resolve(); // 机械臂未启动，直接放行
    if (ensuringArmStop) return ensuringArmStop;

    // 显示用户提示
    setNavStatus('机械臂已启动，正在安全回Home并停止...');

    // 使用"Web 回Home按钮"的固定轨迹方式回 Home（简化为固定时延，不再依赖 /joint_states）
    const GOAL = [0.0, 0.5, -1.3, 0.0, 0.0, 0.0];
    const DURATION = { sec: 4, nanosec: 0 };
    const WAIT_MS = 4500; // 等待轨迹执行时间

    ensuringArmStop = new Promise((resolve)=>{
      let done = false;
      const finish = () => {
        if (done) return; done = true;
        try{ if (webStatusPub) webStatusPub.publish(new ROSLIB.Message({ data: 'Web: calling /newarm/stop_all' })); }catch(_){ }
        const stopSrv = srvStopAllRef || new ROSLIB.Service({ ros, name: '/newarm/stop_all', serviceType: 'std_srvs/Trigger' });
        try {
          stopSrv.callService(new ROSLIB.ServiceRequest({}), (_)=>{ 
            armLikelyActive = false; 
            try{ if(btnStartArmRef){ btnStartArmRef.textContent='开启机械臂'; btnStartArmRef.classList.remove('secondary'); btnStartArmRef.disabled=false; } }catch(_){ } 
            setNavStatus('机械臂已安全停止，可继续导航');
            resolve(); 
          }, (_)=>{ 
            armLikelyActive = false; 
            try{ if(btnStartArmRef){ btnStartArmRef.textContent='开启机械臂'; btnStartArmRef.classList.remove('secondary'); btnStartArmRef.disabled=false; } }catch(_){ } 
            setNavStatus('机械臂停止失败，但继续导航');
            resolve(); 
          });
        } catch(_) { 
          armLikelyActive = false; 
          try{ if(btnStartArmRef){ btnStartArmRef.textContent='开启机械臂'; btnStartArmRef.classList.remove('secondary'); btnStartArmRef.disabled=false; } }catch(_){ } 
          setNavStatus('机械臂停止异常，但继续导航');
          resolve(); 
        }
      };

      try {
        // 1) 发送固定轨迹（必须包含 header 和速度信息）
        let pub = trajectoryPub;
        if (!pub) pub = new ROSLIB.Topic({ ros, name: '/joint_trajectory_controller/joint_trajectory', messageType: 'trajectory_msgs/JointTrajectory' });
        
        // 构造完整的轨迹消息
        const nowSec = Date.now() / 1000.0;
        const traj = new ROSLIB.Message({ 
          header: {
            stamp: { sec: Math.floor(nowSec), nanosec: Math.floor((nowSec % 1) * 1e9) },
            frame_id: ''
          },
          joint_names: JOINT_NAMES, 
          points: [
            { 
              positions: GOAL, 
              velocities: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],  // 终点速度为0
              time_from_start: DURATION 
            }
          ] 
        });
        
        try{ if (webStatusPub) webStatusPub.publish(new ROSLIB.Message({ data: 'Web: publish Home trajectory' })); }catch(_){ }
        pub.publish(traj);
        // 2) 固定时延后停止 arm 栈
        setTimeout(finish, WAIT_MS);
      } catch(_) {
        // 任意异常直接进入停止阶段
        finish();
      }
    }).finally(()=>{ ensuringArmStop = null; });

    return ensuringArmStop;
  }

  // ======== 导航渲染与逻辑函数 ========
  function yawFromQuat(qx, qy, qz, qw) {
    const s = 2 * (qw * qz + qx * qy);
    const c = 1 - 2 * (qy * qy + qz * qz);
    return Math.atan2(s, c);
  }
  function quatFromYaw(yaw) { return { x:0, y:0, z:Math.sin(yaw/2), w:Math.cos(yaw/2) }; }
  function updatePose(x,y,yaw){
    lastWorldPose = { x, y, yaw };
    const xEl = document.getElementById('pos-x'); const yEl = document.getElementById('pos-y'); const yawEl = document.getElementById('yaw');
    if (xEl) xEl.textContent = x.toFixed(2);
    if (yEl) yEl.textContent = y.toFixed(2);
    if (yawEl) yawEl.textContent = yaw.toFixed(2);
    drawPoseOnMap(x,y,yaw);
  }
  
  // [REPLACED] 更新 handleScoutStatus (包含电量条逻辑)
  function handleScoutStatus(msg){
    try{
      const raw_volt = msg.battery_voltage || 0;
      const volt = raw_volt + 0.6; // [FIX] +0.6V 修正

      // [NEW] 7S 锂电池算法
      // **请根据您的实际电池规格修改这两个值**
      const VOLTAGE_MAX = 29.4; // 100% (7S * 4.2V)
      const VOLTAGE_MIN = 22.4; // 0%   (7S * 3.2V)

      let pct = ((volt - VOLTAGE_MIN) / (VOLTAGE_MAX - VOLTAGE_MIN)) * 100;
      pct = Math.min(100, Math.max(0, pct)); // 限制 0-100
      const pct_int = pct.toFixed(0);

      // --- 更新文本显示 ---
      const el = document.getElementById('battery-status'); 
      if (el) {
        el.textContent = `${volt.toFixed(1)} V (${pct_int}%)`;
      }
      
      // --- [NEW] 更新电量条 ---
      const barFill = document.getElementById('battery-bar-fill');
      if (barFill) {
          barFill.style.width = pct_int + '%';
          
          // 根据电量改变颜色
          if (pct_int > 50) {
              barFill.style.backgroundColor = '#2ecc71'; // 绿色
          } else if (pct_int > 20) {
              barFill.style.backgroundColor = '#f39c12'; // 黄色
          } else {
              barFill.style.backgroundColor = '#e74c3c'; // 红色
          }
      }

    }catch(e){
      console.error("Error in handleScoutStatus:", e);
    }
  }

  function handleNavStatus(msg){
    try{
      const now = Date.now()/1000;
      if (now < ignoreSuccessUntil) return;
      const arr = msg.status_list || [];
      let hasSuccess = false;
      for (let i=0;i<arr.length;i++){ const st = arr[i]; if (st && typeof st.status==='number' && st.status===4){ hasSuccess=true; break; } }
      if (hasSuccess && !nav2Succeeded){ nav2Succeeded=true; nav2SucceededAt=now; const w = waypoints[patrolIndex]; if (w) setNavStatus(`已到达：${w.name}`); }
      else if (!hasSuccess){ nav2Succeeded=false; nav2SucceededAt=0; }
    }catch(e){}
  }
  function handleMapRoslib(grid){
    const info = grid.info; const width=info.width, height=info.height, res=info.resolution; const originX=info.origin.position.x, originY=info.origin.position.y;
    mapInfo = { width, height, resolution: res, origin: { x: originX, y: originY } };
    if (!mapOffscreen) mapOffscreen = document.createElement('canvas');
    mapOffscreen.width = width; mapOffscreen.height = height; const ctx = mapOffscreen.getContext('2d');
    const img = ctx.createImageData(width, height);
    for (let y=0;y<height;y++){
      for (let x=0;x<width;x++){
        const idx = x + y*width; const v = grid.data[idx]; const dy = (height-1-y); const di = (x + dy*width) * 4;
        let r=0,g=0,b=0,a=255; if (v===-1){ r=g=b=20; } else if (v===0){ r=g=b=240; }
        img.data[di]=r; img.data[di+1]=g; img.data[di+2]=b; img.data[di+3]=a;
      }
    }
    ctx.putImageData(img,0,0);
    const sx = (mapCanvas ? mapCanvas.width : 1) / width; const sy = (mapCanvas ? mapCanvas.height : 1) / height;
    baseScale = Math.min(sx, sy); baseOffsetX = (mapCanvas.width - width * baseScale)/2; baseOffsetY = (mapCanvas.height - height * baseScale)/2;
    updateViewTransform(); drawPoseOnMap(lastWorldPose.x, lastWorldPose.y, lastWorldPose.yaw);
  }
  function updateViewTransform(){ mapScale = baseScale * userZoom; mapOffsetX = baseOffsetX + panX; mapOffsetY = baseOffsetY + panY; }
  function worldToCanvas(x,y){ if(!mapInfo){ const cx=mapCanvas.width/2, cy=mapCanvas.height/2, s=50; return { px: cx + x*s, py: cy - y*s }; } const wx=(x-mapInfo.origin.x)/mapInfo.resolution; const wy=(y-mapInfo.origin.y)/mapInfo.resolution; const px=mapOffsetX + wx*mapScale; const py=mapOffsetY + (mapInfo.height - wy)*mapScale; return { px, py }; }
  function canvasToWorld(px,py){ if(!mapInfo){ const s=50, cx=mapCanvas.width/2, cy=mapCanvas.height/2; return { x: (px-cx)/s, y: (cy-py)/s }; } const wx=(px-mapOffsetX)/mapScale; const wy=(py-mapOffsetY)/mapScale; const x = wx*mapInfo.resolution + mapInfo.origin.x; const y = (mapInfo.height-wy)*mapInfo.resolution + mapInfo.origin.y; return { x, y }; }
  function drawPoseOnMap(x,y,yaw){ if(!mapCtx) return; if(!frameCanvas){ frameCanvas=document.createElement('canvas'); frameCtx=frameCanvas.getContext('2d'); } if(frameCanvas.width!==mapCanvas.width||frameCanvas.height!==mapCanvas.height){ frameCanvas.width=mapCanvas.width; frameCanvas.height=mapCanvas.height; }
    frameCtx.save(); frameCtx.setTransform(1,0,0,1,0,0); frameCtx.clearRect(0,0,frameCanvas.width,frameCanvas.height); frameCtx.fillStyle='#111'; frameCtx.fillRect(0,0,frameCanvas.width,frameCanvas.height); frameCtx.imageSmoothingEnabled=false;
    if(mapOffscreen){ frameCtx.drawImage(mapOffscreen,0,0,mapOffscreen.width,mapOffscreen.height,mapOffsetX,mapOffsetY,mapOffscreen.width*mapScale,mapOffscreen.height*mapScale); }
    const p = worldToCanvas(x,y); latestPose={x:p.px,y:p.py,yaw}; frameCtx.fillStyle='#2ecc71'; frameCtx.beginPath(); frameCtx.arc(p.px,p.py,5,0,Math.PI*2); frameCtx.fill(); const len=20; const ex=p.px+len*Math.cos(yaw); const ey=p.py-len*Math.sin(yaw); frameCtx.strokeStyle='#2ecc71'; frameCtx.beginPath(); frameCtx.moveTo(p.px,p.py); frameCtx.lineTo(ex,ey); frameCtx.stroke();
    if (placingGoal && goalPreview){ frameCtx.strokeStyle='#e67e22'; frameCtx.fillStyle='#e67e22'; frameCtx.beginPath(); frameCtx.arc(goalPreview.px,goalPreview.py,5,0,Math.PI*2); frameCtx.fill(); const gex=goalPreview.px+25*Math.cos(goalPreview.yaw); const gey=goalPreview.py-25*Math.sin(goalPreview.yaw); frameCtx.beginPath(); frameCtx.moveTo(goalPreview.px,goalPreview.py); frameCtx.lineTo(gex,gey); frameCtx.stroke(); }
    if (addingWaypoint && wpPreview){ frameCtx.strokeStyle='#3498db'; frameCtx.fillStyle='#3498db'; frameCtx.beginPath(); frameCtx.arc(wpPreview.px,wpPreview.py,5,0,Math.PI*2); frameCtx.fill(); const gex=wpPreview.px+25*Math.cos(wpPreview.yaw); const gey=wpPreview.py-25*Math.sin(wpPreview.yaw); frameCtx.beginPath(); frameCtx.moveTo(wpPreview.px,wpPreview.py); frameCtx.lineTo(gex,gey); frameCtx.stroke(); }
    for (let i=0;i<waypoints.length;i++){ const w=waypoints[i]; const wp=worldToCanvas(w.x,w.y); const r=4; frameCtx.fillStyle=(w.id===currentTargetWpId)?'#e74c3c':'#2980b9'; frameCtx.beginPath(); frameCtx.arc(wp.px,wp.py,r,0,Math.PI*2); frameCtx.fill(); const ex2=wp.px+18*Math.cos(w.yaw); const ey2=wp.py-18*Math.sin(w.yaw); frameCtx.strokeStyle='#2980b9'; frameCtx.beginPath(); frameCtx.moveTo(wp.px,wp.py); frameCtx.lineTo(ex2,ey2); frameCtx.stroke(); frameCtx.fillStyle='#ecf0f1'; frameCtx.font='12px sans-serif'; frameCtx.fillText(String(i+1), wp.px+6, wp.py-6); }
    frameCtx.restore(); mapCtx.save(); mapCtx.setTransform(1,0,0,1,0,0); mapCtx.clearRect(0,0,mapCanvas.width,mapCanvas.height); mapCtx.drawImage(frameCanvas,0,0); mapCtx.restore(); }
  function onMapMouseDown(e){ if(!mapCanvas) return; const rect=mapCanvas.getBoundingClientRect(); if(e.button===0){ const mx=e.clientX-rect.left, my=e.clientY-rect.top; if(addingWaypoint){ wpStart={px:mx,py:my}; wpPreview={px:mx,py:my,yaw:0}; } else if(placingGoal){ goalStart={px:mx,py:my}; goalPreview={px:mx,py:my,yaw:0}; } drawPoseOnMap(lastWorldPose.x,lastWorldPose.y,lastWorldPose.yaw); } else if(e.button===2){ window.__is_panning=true; window.__pan_last_x=e.clientX-rect.left; window.__pan_last_y=e.clientY-rect.top; } }
  function onMapMouseMove(e){ if(!mapCanvas) return; const rect=mapCanvas.getBoundingClientRect(); if((placingGoal && goalStart) || (addingWaypoint && wpStart)){ const mx=e.clientX-rect.left, my=e.clientY-rect.top; const dx=mx-goalStart.px, dy=my-goalStart.py; const yaw=Math.atan2(-dy,dx); if(placingGoal && goalStart){ goalPreview={px:goalStart.px,py:goalStart.py,yaw}; } if(addingWaypoint && wpStart){ wpPreview={px:wpStart.px,py:wpStart.py,yaw}; } }
    if (window.__is_panning){ const mx=e.clientX-rect.left, my=e.clientY-rect.top; const dx=mx-window.__pan_last_x, dy=my-window.__pan_last_y; panX+=dx; panY+=dy; updateViewTransform(); window.__pan_last_x=mx; window.__pan_last_y=my; }
    drawPoseOnMap(lastWorldPose.x,lastWorldPose.y,lastWorldPose.yaw);
  }
  function onMapMouseUp(e){ if(!mapCanvas) return; const rect=mapCanvas.getBoundingClientRect(); if(e.button===0){ const mx=e.clientX-rect.left, my=e.clientY-rect.top; if(placingGoal && goalStart){ const startWorld=canvasToWorld(goalStart.px,goalStart.py); let yaw=0; const dx=mx-goalStart.px, dy=my-goalStart.py; yaw = (Math.hypot(dx,dy)>3) ? Math.atan2(-dy,dx) : lastWorldPose.yaw; sendNavGoal(startWorld.x,startWorld.y,yaw); placingGoal=false; goalStart=null; goalPreview=null; }
      else if(addingWaypoint && wpStart){ const startWorld=canvasToWorld(wpStart.px,wpStart.py); let yaw=0; const dx=mx-wpStart.px, dy=my-wpStart.py; yaw=(Math.hypot(dx,dy)>3)?Math.atan2(-dy,dx):lastWorldPose.yaw; const nm = prompt('请输入工作点名称','')||''; addWaypoint({ name:nm, x:startWorld.x, y:startWorld.y, yaw }); addingWaypoint=false; wpStart=null; wpPreview=null; }
    } else if(e.button===2){ window.__is_panning=false; }
    drawPoseOnMap(lastWorldPose.x,lastWorldPose.y,lastWorldPose.yaw);
  }
  function onMapWheel(e){ if(!mapInfo) return; e.preventDefault(); const rect=mapCanvas.getBoundingClientRect(); const mx=e.clientX-rect.left, my=e.clientY-rect.top; const before=canvasToWorld(mx,my); const step=Math.pow(1.001, -e.deltaY); userZoom=Math.min(ZOOM_MAX, Math.max(ZOOM_MIN, userZoom*step)); updateViewTransform(); const after=worldToCanvas(before.x,before.y); panX += (mx - after.px); panY += (my - after.py); updateViewTransform(); drawPoseOnMap(lastWorldPose.x,lastWorldPose.y,lastWorldPose.yaw); }
  
  function bindHold(button, onTickCallback) {
      const start = () => {
          if (sendTimer) clearInterval(sendTimer);
          onTickCallback(); 
          sendTimer = setInterval(onTickCallback, 100);
      };
      const end = () => {
          if (sendTimer) {
              clearInterval(sendTimer);
              sendTimer = null;
          }
          sendCmdVel(0, 0);
      };
      if (button) {
          button.addEventListener('mousedown', start);
          button.addEventListener('touchstart', start);
          ['mouseup', 'mouseleave', 'touchend', 'touchcancel'].forEach(evt => button.addEventListener(evt, end));
      }
  }

  function sendCmdVel(lx, az){ if(!cmdVel) return; const msg = new ROSLIB.Message({ linear:{x:lx,y:0,z:0}, angular:{x:0,y:0,z:az} }); cmdVel.publish(msg); }
  function cancelPlacingGoal(){ placingGoal=false; goalStart=null; goalPreview=null; drawPoseOnMap(lastWorldPose.x,lastWorldPose.y,lastWorldPose.yaw); }
  function setNavStatus(text){ const el = document.getElementById('nav-status'); if(el) el.textContent = text; }
  function autoWpName(){ const idx=waypoints.length+1; return `WP-${idx}`; }
  function saveWaypoints(){ try{ const data={ waypoints, patrolParams }; localStorage.setItem('ros2_mapping_waypoints', JSON.stringify(data)); }catch(e){} }
  function loadWaypoints(){ try{ const raw=localStorage.getItem('ros2_mapping_waypoints'); if(!raw) return; const data=JSON.parse(raw); waypoints = Array.isArray(data.waypoints) ? data.waypoints : []; if (data.patrolParams) patrolParams = Object.assign(patrolParams, data.patrolParams); }catch(e){} }
  function addWaypoint(w){ const id=Date.now()+'-'+Math.floor(Math.random()*1000); const name=w.name&&w.name.trim()?w.name.trim():autoWpName(); const entry={ id, name, x:Number(w.x), y:Number(w.y), yaw:Number(w.yaw) }; waypoints.push(entry); saveWaypoints(); renderWaypointList(); drawPoseOnMap(lastWorldPose.x,lastWorldPose.y,lastWorldPose.yaw); }
  function addWaypointFromCurrent(){ addWaypoint({ name:'', x:lastWorldPose.x, y:lastWorldPose.y, yaw:lastWorldPose.yaw }); }
  function addWaypointManual(wpNameInput, wpXInput, wpYInput, wpYawInput){ const name=(wpNameInput && wpNameInput.value)||''; const x=parseFloat(wpXInput.value), y=parseFloat(wpYInput.value), yaw=parseFloat(wpYawInput.value); if(Number.isFinite(x)&&Number.isFinite(y)&&Number.isFinite(yaw)){ addWaypoint({ name, x, y, yaw }); } else { alert('请输入有效的 X/Y/Yaw'); } }
  function renderWaypointList(){ const listNode=document.getElementById('waypoint-list'); if(!listNode) return; listNode.innerHTML=''; waypoints.forEach((w,idx)=>{ const li=document.createElement('li'); const title=document.createElement('div'); title.textContent=`${idx+1}. ${w.name}  (x=${w.x.toFixed(2)}, y=${w.y.toFixed(2)}, yaw=${w.y.toFixed(2)})`; li.appendChild(title); const btnRow=document.createElement('div'); const navBtn=document.createElement('button'); navBtn.textContent='导航到'; const upBtn=document.createElement('button'); upBtn.textContent='上移'; const downBtn=document.createElement('button'); downBtn.textContent='下移'; const delBtn=document.createElement('button'); delBtn.textContent='删除'; btnRow.appendChild(navBtn); btnRow.appendChild(upBtn); btnRow.appendChild(downBtn); btnRow.appendChild(delBtn); li.appendChild(btnRow); navBtn.onclick=()=>navigateToWaypoint(w.id); upBtn.onclick=()=>{ if(idx>0){ const t=waypoints[idx-1]; waypoints[idx-1]=waypoints[idx]; waypoints[idx]=t; saveWaypoints(); renderWaypointList(); drawPoseOnMap(lastWorldPose.x,lastWorldPose.y,lastWorldPose.yaw);} }; downBtn.onclick=()=>{ if(idx<waypoints.length-1){ const t=waypoints[idx+1]; waypoints[idx+1]=waypoints[idx]; waypoints[idx]=t; saveWaypoints(); renderWaypointList(); drawPoseOnMap(lastWorldPose.x,lastWorldPose.y,lastWorldPose.yaw);} }; delBtn.onclick=()=>{ waypoints = waypoints.filter(x => x.id !== w.id); saveWaypoints(); renderWaypointList(); drawPoseOnMap(lastWorldPose.x,lastWorldPose.y,lastWorldLPo.se.yaw); }; listNode.appendChild(li); }); }
  function exportWaypoints(){ const data={ waypoints, patrolParams }; const blob=new Blob([JSON.stringify(data,null,2)],{type:'application/json'}); const url=URL.createObjectURL(blob); const a=document.createElement('a'); a.href=url; a.download='waypoints.json'; a.click(); URL.revokeObjectURL(url); }
  function importWaypoints(evt){ const file=evt.target.files && evt.target.files[0]; if(!file) return; const reader=new FileReader(); reader.onload=()=>{ try{ const data=JSON.parse(reader.result); waypoints = Array.isArray(data.waypoints)?data.waypoints:[]; if(data.patrolParams) patrolParams = Object.assign(patrolParams, data.patrolParams); saveWaypoints(); renderWaypointList(); drawPoseOnMap(lastWorldPose.x,lastWorldPose.y,lastWorldPose.yaw); }catch(e){ alert('JSON 解析失败'); } }; reader.readAsText(file); }
  function _navigateToWaypointNow(id){ const w=waypoints.find(x=>x.id===id); if(!w) return; currentTargetWpId=id; sendNavGoal(w.x,w.y,w.yaw); setNavStatus(`导航中 → ${w.name}`); drawPoseOnMap(lastWorldPose.x,lastWorldPose.y,lastWorldPose.yaw); }
  function navigateToWaypoint(id){ homeAndStopArmIfNeeded().then(()=>{ _navigateToWaypointNow(id); }); }
  function _startPatrolNow(){ if(!waypoints.length){ alert('没有工作点'); return; } if(patrolRunning){ alert('巡航已在进行'); return; } patrolIndex=0; patrolRunning=true; patrolPaused=false; nav2Succeeded=false; nav2SucceededAt=0; const w=waypoints[patrolIndex]; currentTargetWpId=w.id; if(isArrived(w)){ nav2Succeeded=true; nav2SucceededAt=Date.now()/1000; setNavStatus(`已到达：${w.name}`); } else { sendNavGoal(w.x,w.y,w.yaw); setNavStatus(`导航中 → ${w.name}`); lastGoalSentAt=Date.now()/1000; } if(patrolTimer) clearTimeout(patrolTimer); patrolTimer=setTimeout(tickPatrol, 500); }
  function startPatrol(){ homeAndStopArmIfNeeded().then(()=>{ _startPatrolNow(); }); }
  function pausePatrol(){ patrolPaused=true; }
  function resumePatrol(){ if(patrolRunning){ patrolPaused=false; tickPatrol(); } }
  function stopPatrol(){ patrolRunning=false; patrolPaused=false; currentTargetWpId=null; if(patrolTimer){ clearTimeout(patrolTimer); patrolTimer=null; } drawPoseOnMap(lastWorldPose.x,lastWorldPose.y,lastWorldPose.yaw); }
  function tickPatrol(){ if(!patrolRunning) return; if(patrolPaused){ patrolTimer=setTimeout(tickPatrol,500); return; } if(!waypoints.length){ stopPatrol(); return; } const now=Date.now()/1000; const w=waypoints[patrolIndex]; if(nav2Succeeded){ const dwell=patrolParams.dwell||1.0; if(now - nav2SucceededAt >= dwell){ patrolIndex+=1; if(patrolIndex>=waypoints.length){ if(patrolParams.loop) patrolIndex=0; else { setNavStatus('巡航完成'); stopPatrol(); return; } } const next=waypoints[patrolIndex]; currentTargetWpId=next.id; nav2Succeeded=false; nav2SucceededAt=0; if(isArrived(next)){ nav2Succeeded=true; nav2SucceededAt=now; setNavStatus(`已到达：${next.name}`); } else { sendNavGoal(next.x,next.y,next.yaw); setNavStatus(`导航中 → ${next.name}`); lastGoalSentAt=now; } } else { setNavStatus(`已到达：${w.name} (驻留${(dwell - (now - nav2SucceededAt)).toFixed(1)}s)`); } }
    else { if ((now - lastGoalSentAt > 5.0) && isArrived(w)){ nav2Succeeded=true; nav2SucceededAt=now; setNavStatus(`已到达：${w.name}`); } else if (patrolParams.timeout && (now - lastGoalSentAt > patrolParams.timeout)){ patrolIndex+=1; if(patrolIndex>=waypoints.length){ if(patrolParams.loop) patrolIndex=0; else { stopPatrol(); return; } } const next=waypoints[patrolIndex]; currentTargetWpId=next.id; nav2Succeeded=false; nav2SucceededAt=0; if(isArrived(next)){ nav2Succeeded=true; nav2SucceededAt=now; setNavStatus(`已到达：${next.name}`); } else { sendNavGoal(next.x,next.py,next.yaw); setNavStatus(`导航中 → ${next.name}`); lastGoalSentAt=now; } } else { setNavStatus(`导航中 → ${w.name}`); } }
    drawPoseOnMap(lastWorldPose.x,lastWorldPose.y,lastWorldPose.yaw); if(patrolTimer) clearTimeout(patrolTimer); patrolTimer=setTimeout(tickPatrol, 300);
  }
  function isArrived(w){ const dx=lastWorldPose.x-w.x, dy=lastWorldPose.y-w.y; const dist=Math.hypot(dx,dy); const yawErr=Math.atan2(Math.sin(lastWorldPose.yaw - w.yaw), Math.cos(lastWorldPose.yaw - w.yaw)); const okYaw = patrolParams.ignoreYaw ? true : Math.abs(yawErr) <= patrolParams.yaw; return dist <= patrolParams.dist && okYaw; }
  function _sendNavGoalNow(x,y,yaw){ const nowSec=Date.now()/1000.0; const poseMsg={ header:{ frame_id:'map', stamp:{ sec:Math.floor(nowSec), nanosec: Math.floor((nowSec%1)*1e9) } }, pose:{ position:{x,y,z:0}, orientation: quatFromYaw(yaw||0) } }; nav2Succeeded=false; nav2SucceededAt=0; ignoreSuccessUntil=nowSec+0.5; const goalTopic=new ROSLIB.Topic({ ros, name:'/goal_pose', messageType:'geometry_msgs/PoseStamped' }); goalTopic.publish(new ROSLIB.Message(poseMsg)); }
  function sendNavGoal(x,y,yaw){ homeAndStopArmIfNeeded().then(()=>{ _sendNavGoalNow(x,y,yaw); }); }

  // 绑定巡航按钮
  const patrolStart = document.getElementById('patrol-start');
  const patrolPause = document.getElementById('patrol-pause');
  const patrolResume = document.getElementById('patrol-resume');
  const patrolStop = document.getElementById('patrol-stop');
  if (patrolStart) patrolStart.onclick = () => startPatrol();
  if (patrolPause) patrolPause.onclick = () => pausePatrol();
  if (patrolResume) patrolResume.onclick = () => resumePatrol();
  if (patrolStop) patrolStop.onclick = () => stopPatrol();

  // ======== 回Home 按钮（修复：增加 header 和速度信息） ========
  const btnHome = document.getElementById('btn-home-arm');
  if (btnHome) btnHome.onclick = () => {
    const goal = [0.0, 0.5, -1.3, 0.0, 0.0, 0.0];
    const duration = { sec: 4, nanosec: 0 };
    if (trajectoryPub) {
      const nowSec = Date.now() / 1000.0;
      const msg = new ROSLIB.Message({
        header: {
          stamp: { sec: Math.floor(nowSec), nanosec: Math.floor((nowSec % 1) * 1e9) },
          frame_id: ''
        },
        joint_names: JOINT_NAMES,
        points: [{ 
          positions: goal, 
          velocities: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
          time_from_start: duration 
        }]
      });
      trajectoryPub.publish(msg);
    } else if (trajActionClient) {
      const goalMsg = {
        trajectory: { 
          header: { stamp: { sec: 0, nanosec: 0 }, frame_id: '' },
          joint_names: JOINT_NAMES, 
          points: [{ 
            positions: goal, 
            velocities: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            time_from_start: duration 
          }] 
        }
      };
      const g = new ROSLIB.Goal({ actionClient: trajActionClient, goalMessage: goalMsg });
      g.send();
    } else {
      alert('控制通道未就绪（trajectory/action）');
    }
  };
});



