"""采集展示文件：深度伪彩与 ArUco 标注；只记录观测，不判定照片合规。

深度16UC1按毫米、32FC1按米解释，固定0.25至3米 TURBO 映射与RViz一致。
原始深度以无损NPY保存到程序数据目录；显示PNG不可用于反算深度。
"""
from pathlib import Path
import cv2
import numpy as np

DEPTH_DISPLAY = dict(min_m=.25, max_m=3., colormap='TURBO', invalid_color='black')


def depth_color(depth, encoding):
    raw=np.asarray(depth)
    if encoding=='16UC1':
        meters=raw.astype(np.float32)*.001
        valid=(raw>0)&(raw<65535)
    elif encoding=='32FC1':
        meters=raw.astype(np.float32)
        valid=np.isfinite(meters)&(meters>0)
    else:raise ValueError('深度单位未定义: '+encoding)
    scaled=np.clip((np.where(valid,meters,0)-.25)*255/2.75,0,255).astype(np.uint8)
    color=cv2.applyColorMap(scaled,cv2.COLORMAP_TURBO)
    color[~valid]=0
    return color


def annotate_aruco(color, K=None, D=None, side_m=.05):
    """对同一张RGB检测全部ID，记录角点和可选PnP；不设质量准入条件。"""
    pixels=color.copy()
    dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    params=cv2.aruco.DetectorParameters_create()
    params.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
    corners,ids,_=cv2.aruco.detectMarkers(cv2.cvtColor(color,cv2.COLOR_BGR2GRAY),dictionary,parameters=params)
    observations=[]
    if ids is not None:
        cv2.aruco.drawDetectedMarkers(pixels,corners,ids)
        half=side_m/2
        obj=np.array([[-half,half,0],[half,half,0],[half,-half,0],[-half,-half,0]],np.float32)
        for corner,mid in zip(corners,ids.ravel()):
            row=dict(id=int(mid),corners_px=corner.reshape(4,2).tolist(),side_m=side_m)
            if K is not None:
                ok,rvec,tvec=cv2.solvePnP(obj,corner.reshape(4,2),np.asarray(K,float).reshape(3,3),np.asarray(D if D is not None else [],float),flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if ok:
                    row.update(rvec=rvec.ravel().tolist(),position_camera_m=tvec.ravel().tolist())
                    cv2.drawFrameAxes(pixels,np.asarray(K,float).reshape(3,3),np.asarray(D if D is not None else [],float),rvec,tvec,.025)
            observations.append(row)
    cv2.putText(pixels,'DICT_4X4_50 | IDs: '+','.join(str(o['id']) for o in observations),(8,22),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,200,255),1,cv2.LINE_AA)
    return pixels,observations


def write_image(path,pixels):
    if not cv2.imwrite(str(path),pixels):raise OSError('图像写入失败: '+str(path))


def save_capture_images(directory,stem,color,depth=None,encoding=None,K=None,D=None):
    """输出RGB、同帧标注、伪彩深度及独立原始程序数据，返回文件索引。"""
    directory=Path(directory)
    files=dict(rgb=f'{stem}_rgb.png',aruco=f'{stem}_aruco.png')
    write_image(directory/files['rgb'],color)
    annotated,observations=annotate_aruco(color,K,D)
    write_image(directory/files['aruco'],annotated)
    if depth is not None:
        raw_dir=directory/'raw_depth';raw_dir.mkdir(exist_ok=True)
        files.update(depth=f'{stem}_depth.png',depth_raw=f'raw_depth/{stem}.npy')
        np.save(directory/files['depth_raw'],depth,allow_pickle=False)
        write_image(directory/files['depth'],depth_color(depth,encoding))
    return dict(files=files,aruco_detections=observations,depth_display=DEPTH_DISPLAY,
                quality_evaluation='not_performed')
