% Headless re-implementation of the tracking loop of src/main_script_train.m
% (MOTBeyondPixels, ICRA 2018) for the OSRR replication.
%
% It calls the UNMODIFIED upstream functions (propagateDetections,
% generateScoreMatrices, munkres, generateDataForKITTIEvaluation) and keeps
% the upstream constants (camera height, avg car size, sigma_3D, yaw prior,
% Hungarian association with score > 0). Differences w.r.t. the upstream
% script: no figure/imshow; detections, K and ego-motion come from files
% (the authors' Data/ archive is no longer downloadable); the 2D-2D
% appearance cue is optional (its CNN features are not available).
%
%   bp_track(det_file, K_file, motion_file, w, out_file)
%     det_file    : rows [frame(1-based) x1 y1 x2 y2]
%     K_file      : 3x3 intrinsics
%     motion_file : rows [frame_i tx ty tz]  translation of static points from
%                   camera frame i to frame i+1 (metres); '' -> zero motion
%     w           : [c33 c32 c22 ciou] weights (ciou = plain 2D IoU baseline)
%     out_file    : KITTI-eval style rows [frame id x1 y1 x2 y2 0.9] (upstream format)
function bp_track(det_file, K_file, motion_file, w, out_file)
  warning('off','all');
  c33 = w(1); c32 = w(2); c22 = w(3); ciou = w(4);

  n = [0; 1; 0]; h = 1.72;
  avgCar_Sz = [4.3; 2; 2]; sz_ub = [34; 31.5; 31.5]; sz_lb = [-34; -31.5; -31.5];
  K = load(K_file);
  params_carCuboid = struct('avg_Sz', avgCar_Sz, 'sz_ub', sz_ub, 'sz_lb', sz_lb);
  params_2D3D      = struct('K', K, 'n', n, 'h', h);
  detection = struct('dno', -1.0, 'bbox', zeros(4,1), 'sigma_2D', zeros(3,3), ...
                     'yaw', 0.0, 'bvolume', [], 'bvolume_proj', [], 'k', [], ...
                     'origin', zeros(3,1), 'start_frame', -1.0, 'end_frame', -1.0, ...
                     'sigma_3D', zeros(4,4));
  sigma3D = [1.3 0 0 0; 0 1.1 0 0; 0 0 1.1 0; 0 0 0 deg2rad(0)];

  D = load(det_file);
  nf = max(D(:,1));
  detections = cell(nf,1);
  for f = 1:nf
    detections{f} = D(D(:,1)==f, 2:5);
  end
  if isempty(motion_file)
    M = zeros(nf, 4); M(:,1) = 1:nf;
  else
    M = load(motion_file);
  end

  global_id = 1; result_for_kitti_eval = []; first_time = 1;
  t0 = tic;
  for i = 1:nf-1
    if first_time
      num_detectionsQ = size(detections{i},1);
      detectionsQ = cell(1, num_detectionsQ);
      for j = 1:num_detectionsQ
        detectionsQ{j} = detection; detectionsQ{j}.dno = global_id;
        detectionsQ{j}.bbox = detections{i}(j,1:4); detectionsQ{j}.yaw = deg2rad(-90);
        detectionsQ{j}.sigma_3D = sigma3D; global_id = global_id + 1;
      end
    end
    num_detectionsT = size(detections{i+1},1);
    detectionsT = cell(1, num_detectionsT);
    for j = 1:num_detectionsT
      detectionsT{j} = detection; detectionsT{j}.dno = -1;
      detectionsT{j}.bbox = detections{i+1}(j,1:4); detectionsT{j}.yaw = deg2rad(-90);
      detectionsT{j}.sigma_3D = sigma3D;
    end

    mrow = M(M(:,1)==i, 2:4);
    if isempty(mrow), mrow = [0 0 0]; end
    motion = [mrow(:); deg2rad(0)];

    nq = numel(detectionsQ); nt = numel(detectionsT);
    if nq > 0 && nt > 0
      [detectionsQ, detectionsT] = propagateDetections(detectionsQ, detectionsT, ...
                                     params_2D3D, params_carCuboid, motion);
      [s33, s32] = generateScoreMatrices(detectionsQ, detectionsT);
      siou = zeros(nq, nt);
      if ciou ~= 0
        for a = 1:nq
          for b = 1:nt
            siou(a,b) = iou2d(detectionsQ{a}.bbox, detectionsT{b}.bbox);
          end
        end
      end
      scoreMat_all = c33*s33 + c32*s32 + ciou*siou;   % c22 (appearance) unavailable
      [assign, ~] = munkres(-scoreMat_all);
      for ii = 1:length(assign)
        if assign(ii) > 0 && scoreMat_all(ii, assign(ii)) > 0.0
          detectionsT{assign(ii)}.dno = detectionsQ{ii}.dno;
        end
      end
    end
    for ii = 1:nt
      if detectionsT{ii}.dno == -1
        detectionsT{ii}.dno = global_id; global_id = global_id + 1;
      end
    end
    if first_time
      result_for_kitti_eval = generateDataForKITTIEvaluation(result_for_kitti_eval, i, detectionsQ, detections);
    end
    result_for_kitti_eval = generateDataForKITTIEvaluation(result_for_kitti_eval, i+1, detectionsT, detections);
    first_time = 0;
    detectionsQ = detectionsT;
  end
  el = toc(t0);
  dlmwrite(out_file, result_for_kitti_eval, ' ');
  printf('[bp_track] %s: %d frames, %d detections, %d track ids, %.1f s (%.1f fps)\n', ...
         out_file, nf, size(result_for_kitti_eval,1), global_id-1, el, (nf-1)/el);
end

function v = iou2d(a, b)
  iw = min(a(3),b(3)) - max(a(1),b(1)); ih = min(a(4),b(4)) - max(a(2),b(2));
  if iw <= 0 || ih <= 0, v = 0; return; end
  inter = iw*ih;
  v = inter / ((a(3)-a(1))*(a(4)-a(2)) + (b(3)-b(1))*(b(4)-b(2)) - inter);
end
