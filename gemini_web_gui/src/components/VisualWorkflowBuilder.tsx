import React, { useState, useCallback, useRef, useEffect } from 'react';
import {
  ReactFlow,
  Background,
  Controls,
  MiniMap,
  Handle,
  Position,
  type Node,
  type Edge,
  addEdge,
  useNodesState,
  useEdgesState,
  useReactFlow,
  MarkerType,
  BackgroundVariant,
  type Connection,
  type NodeProps,
  BaseEdge,
  EdgeLabelRenderer,
  getBezierPath,
  type EdgeProps,
} from '@xyflow/react';
import '@xyflow/react/dist/style.css';
import {
  Play,
  Square,
  Trash2,
  Sparkles,
  CheckCircle2,
  AlertTriangle,
  Zap,
  Copy,
} from 'lucide-react';
import { C, monoFont } from './theme';

export interface WorkflowStepData {
  [key: string]: any;
  id: string;
  action: 'pick' | 'place' | 'dual_arm_pick' | 'dual_arm_circle' | 'dual_arm_place' | 'go_home' | 'wait_mutex';
  robot: string;
  target?: string;
  x?: number;
  y?: number;
  offset_1?: number;
  offset_2?: number;
  tension_offset?: number;
  speed?: string;
  radius?: number;
  plane?: string;
  cycles?: number;
  status: 'idle' | 'WAITING_MUTEX' | 'STAGED_PRE_GATE' | 'EXECUTING' | 'running' | 'success' | 'failed';
  label?: string;
}

// ─────────────────────────────────────────────────────────────
// Custom Node Component: TaskActionNode
// ─────────────────────────────────────────────────────────────
const TaskActionNode = ({ id, data }: NodeProps<Node<WorkflowStepData>>) => {
  const { setNodes, setEdges } = useReactFlow();

  const updateField = (field: keyof WorkflowStepData, val: any) => {
    setNodes((nds) =>
      nds.map((n) => {
        if (n.id === id) {
          return { ...n, data: { ...n.data, [field]: val } };
        }
        return n;
      })
    );
  };

  const handleDuplicate = (e: React.MouseEvent) => {
    e.stopPropagation();
    const newId = `${Date.now()}`;
    setNodes((nds) => {
      const curr = nds.find((n) => n.id === id);
      if (!curr) return nds;
      const dupNode: Node = {
        id: newId,
        type: 'taskAction',
        position: {
          x: curr.position.x + 35,
          y: curr.position.y + 35,
        },
        data: {
          ...curr.data,
          id: newId,
          status: 'idle',
        },
      };
      return [...nds, dupNode];
    });
  };

  const handleDelete = (e: React.MouseEvent) => {
    e.stopPropagation();
    setNodes((nds) => nds.filter((n) => n.id !== id));
    setEdges((eds) => eds.filter((e) => e.source !== id && e.target !== id));
  };

  const getActionColor = () => {
    switch (data.action) {
      case 'pick': return '#3b82f6';
      case 'place': return '#10b981';
      case 'dual_arm_pick': return '#8b5cf6';
      case 'dual_arm_circle': return '#ec4899';
      case 'dual_arm_place': return '#06b6d4';
      case 'wait_mutex': return '#f59e0b';
      case 'go_home': return '#6b7280';
      default: return '#3b82f6';
    }
  };

  const getStatusBorder = () => {
    if (data.status === 'WAITING_MUTEX') return '2px dashed #f59e0b';
    if (data.status === 'STAGED_PRE_GATE') return '2px solid #06b6d4';
    if (data.status === 'EXECUTING' || data.status === 'running') return '2px solid #fbbf24';
    if (data.status === 'success') return '2px solid #10b981';
    if (data.status === 'failed') return '2px solid #ef4444';
    return `1px solid ${C.nodeBorderHi}`;
  };

  const getStatusGlow = () => {
    if (data.status === 'WAITING_MUTEX') return '0 0 16px rgba(245, 158, 11, 0.4)';
    if (data.status === 'STAGED_PRE_GATE') return '0 0 16px rgba(6, 182, 212, 0.4)';
    if (data.status === 'EXECUTING' || data.status === 'running') return '0 0 16px rgba(251, 191, 36, 0.4)';
    if (data.status === 'success') return '0 0 16px rgba(16, 185, 129, 0.4)';
    if (data.status === 'failed') return '0 0 16px rgba(239, 68, 68, 0.4)';
    return C.nodeShadow;
  };

  const color = getActionColor();
  const isDual = data.action.startsWith('dual_arm');

  return (
    <div
      style={{
        background: C.nodeBg,
        border: getStatusBorder(),
        boxShadow: getStatusGlow(),
        borderRadius: 14,
        padding: '12px 14px',
        width: 240,
        color: C.text,
        fontSize: 12,
        position: 'relative',
        transition: 'all 0.2s ease',
      }}
    >
      {/* Input Port (Top) - Sleek Half-Moon Translucent Port */}
      <Handle
        type="target"
        position={Position.Top}
        style={{
          width: 30,
          height: 8,
          top: -4,
          borderRadius: '16px 16px 0 0',
          background: C.nodeBorderHi,
          border: `1px solid ${C.borderHi}`,
          backdropFilter: 'blur(8px)',
          boxShadow: '0 -2px 6px rgba(0, 0, 0, 0.15)',
          cursor: 'crosshair',
          transition: 'all 0.15s ease',
        }}
        title="Input: Connect predecessor step"
      />

      {/* Node Header */}
      <div style={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between', marginBottom: 10 }}>
        <div style={{ display: 'flex', alignItems: 'center', gap: 6 }}>
          <span
            style={{
              padding: '2px 8px',
              borderRadius: 6,
              background: `${color}25`,
              border: `1px solid ${color}50`,
              color: color,
              fontSize: 10.5,
              fontWeight: 800,
              letterSpacing: '0.04em',
              textTransform: 'uppercase',
            }}
          >
            {data.action.replace(/_/g, ' ')}
          </span>
        </div>

        <div style={{ display: 'flex', alignItems: 'center', gap: 6 }}>
          {data.status === 'running' && <Zap size={14} color="#fbbf24" className="animate-spin" />}
          {data.status === 'success' && <CheckCircle2 size={14} color="#10b981" />}
          {data.status === 'failed' && <AlertTriangle size={14} color="#ef4444" />}
          
          <button
            onClick={handleDuplicate}
            style={{
              background: 'transparent',
              border: 'none',
              cursor: 'pointer',
              color: C.textMuted,
              padding: 2,
              display: 'flex',
              alignItems: 'center',
            }}
            onMouseEnter={(e) => (e.currentTarget.style.color = '#38bdf8')}
            onMouseLeave={(e) => (e.currentTarget.style.color = C.textMuted)}
            title="Duplicate step (Copy block)"
          >
            <Copy size={13} />
          </button>

          <button
            onClick={handleDelete}
            style={{
              background: 'transparent',
              border: 'none',
              cursor: 'pointer',
              color: C.textMuted,
              padding: 2,
              display: 'flex',
              alignItems: 'center',
            }}
            onMouseEnter={(e) => (e.currentTarget.style.color = '#ef4444')}
            onMouseLeave={(e) => (e.currentTarget.style.color = C.textMuted)}
            title="Delete step"
          >
            <Trash2 size={13} />
          </button>
        </div>
      </div>

      {/* Interactive Form Controls */}
      <div className="nodrag nopan" style={{ display: 'flex', flexDirection: 'column', gap: 6, fontSize: 11 }}>
        {/* Robot Selector */}
        <div style={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between' }}>
          <span style={{ color: C.textDim, fontWeight: 600 }}>Robot:</span>
          {isDual ? (
            <select
              value={data.robot}
              onChange={(e) => updateField('robot', e.target.value)}
              style={{
                background: C.inputBg,
                border: `1px solid ${C.inputBorder}`,
                borderRadius: 5,
                color: C.inputText,
                fontSize: 11,
                fontWeight: 700,
                padding: '2px 6px',
                outline: 'none',
                cursor: 'pointer',
              }}
            >
              <option value="FR3_1+FR3_2">FR3_1 + FR3_2 (Bimanual)</option>
            </select>
          ) : (
            <select
              value={data.robot}
              onChange={(e) => updateField('robot', e.target.value)}
              style={{
                background: C.inputBg,
                border: `1px solid ${C.inputBorder}`,
                borderRadius: 5,
                color: C.inputText,
                fontSize: 11,
                fontWeight: 700,
                padding: '2px 6px',
                outline: 'none',
                cursor: 'pointer',
              }}
            >
              <option value="FR3_1">FR3_1 (Bottom / Table 1)</option>
              <option value="FR3_2">FR3_2 (Right / Table 2)</option>
              <option value="FR3_3">FR3_3 (Left / Table 3)</option>
            </select>
          )}
        </div>

        {/* Target Selector (for pick actions) */}
        {data.action === 'pick' && (
          <div style={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between' }}>
            <span style={{ color: C.textDim, fontWeight: 600 }}>Target:</span>
            <select
              value={data.target || 'Block1'}
              onChange={(e) => updateField('target', e.target.value)}
              style={{
                background: C.inputBg,
                border: `1px solid ${C.inputBorder}`,
                borderRadius: 5,
                color: C.inputText,
                fontSize: 11,
                fontWeight: 600,
                padding: '2px 6px',
                outline: 'none',
                cursor: 'pointer',
                maxWidth: 145,
              }}
            >
              <optgroup label="Cubes & Cylinders (Tower)">
                <option value="Block1">Block 1 (Red Cube)</option>
                <option value="Block2">Block 2 (Green Cyl)</option>
                <option value="Block3">Block 3 (Blue Cube)</option>
                <option value="Block4">Block 4 (Yellow Cyl)</option>
                <option value="Block5">Block 5 (Magenta Cube)</option>
                <option value="Block6">Block 6 (Cyan Cyl)</option>
                <option value="Block7">Block 7 (Orange Cube)</option>
                <option value="Block8">Block 8 (Purple Cyl)</option>
                <option value="Block9">Block 9 (Lime Cube)</option>
              </optgroup>
              <optgroup label="Mode 3 Deformable Clothes & Laundry Objects">
                <option value="SoftSpongeLeft">SoftSpongeLeft (Left Soft Sponge)</option>
                <option value="SoftPouchRight">SoftPouchRight (Right Silicone Pouch)</option>
                <option value="SoftPillowCenter">SoftPillowCenter (Center Soft Cushion)</option>
                <option value="ClothCornerLeft">ClothCornerLeft (Towel Left Corner)</option>
                <option value="ClothCornerRight">ClothCornerRight (Towel Right Corner)</option>
                <option value="ShirtSleeveLeft">ShirtSleeveLeft (Shirt Left Sleeve)</option>
                <option value="ShirtSleeveRight">ShirtSleeveRight (Shirt Right Sleeve)</option>
              </optgroup>
              <optgroup label="STAMP V2: SDL Vessels & Precision Assembly">
                <option value="ReagentVial_20mL">ReagentVial_20mL (Borosilicate 20mL)</option>
                <option value="SiliconWaferCarrier_100mm">SiliconWaferCarrier_100mm (Wafer Cassette)</option>
                <option value="CrucibleBoat_Alumina">CrucibleBoat_Alumina (Alumina Boat)</option>
                <option value="ChamferedPeg_M12">ChamferedPeg_M12 (Anodized M12 Peg)</option>
                <option value="HexagonalStock_Prism">HexagonalStock_Prism (Hex Prism)</option>
              </optgroup>
              <optgroup label="Conveyor Stream (50Hz Follow)">
                <option value="ConvItem0">ConvItem 0 (Cube 4.5cm)</option>
                <option value="ConvItem1">ConvItem 1 (Upright Cyl)</option>
                <option value="ConvItem2">ConvItem 2 (Compact Cube 3.6cm)</option>
                <option value="ConvItem3">ConvItem 3 (Tall Pillar 6.0cm)</option>
                <option value="ConvItem5">ConvItem 5 (Right Sector Cube)</option>
              </optgroup>
            </select>
          </div>
        )}

        {data.action === 'dual_arm_pick' && (
          <>
            <div style={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between' }}>
              <span style={{ color: C.textDim, fontWeight: 600 }}>Object:</span>
              <select
                value={data.target || 'LongBar'}
                onChange={(e) => {
                  const nextTarget = e.target.value;
                  updateField('target', nextTarget);
                  if (nextTarget === 'DeformableClothTowel' || nextTarget === 'DeformableGarmentShirt') {
                    updateField('tension_offset', 0.035);
                    updateField('offset_1', nextTarget === 'DeformableGarmentShirt' ? -0.20 : -0.18);
                    updateField('offset_2', nextTarget === 'DeformableGarmentShirt' ? 0.20 : 0.18);
                  }
                }}
                style={{
                  background: C.inputBg,
                  border: `1px solid ${C.inputBorder}`,
                  borderRadius: 5,
                  color: C.inputText,
                  fontSize: 11,
                  fontWeight: 600,
                  padding: '2px 6px',
                  outline: 'none',
                  cursor: 'pointer',
                  maxWidth: 145,
                }}
              >
                <option value="DeformableClothTowel">DeformableClothTowel (Cloth Towel)</option>
                <option value="DeformableGarmentShirt">DeformableGarmentShirt (Garment Shirt)</option>
                <option value="LongBar">LongBar (0.8m Blue)</option>
                <option value="FlexibleBasket">FlexibleBasket (Vinyl Pouch)</option>
                <option value="SiliconeSampleBag_DualHandle">SiliconeSampleBag (SOI Tensioned)</option>
                <option value="AsymmetricEngineBracket">AsymmetricEngineBracket (Offset CoM)</option>
                <option value="HeavyEnginePart">HeavyEnginePart (1.0m)</option>
              </select>
            </div>
            <div style={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between' }}>
              <span style={{ color: C.textDim, fontWeight: 600 }}>Tension (m):</span>
              <input
                type="number"
                step="0.005"
                min="0"
                max="0.06"
                value={data.tension_offset ?? ((data.target === 'DeformableClothTowel' || data.target === 'DeformableGarmentShirt') ? 0.035 : 0.0)}
                onChange={(e) => updateField('tension_offset', Math.min(0.06, Math.max(0.0, parseFloat(e.target.value) || 0)))}
                style={{
                  width: 68,
                  background: C.inputBg,
                  border: `1px solid ${C.inputBorder}`,
                  borderRadius: 4,
                  color: C.inputText,
                  fontSize: 11,
                  textAlign: 'center',
                  padding: '2px 3px',
                  fontFamily: monoFont,
                  outline: 'none',
                }}
                title="Outward deformable tension offset in meters [0.000, 0.060]"
              />
            </div>
          </>
        )}

        {/* Coordinate Targets (for place & dual_arm_place) */}
        {(data.action === 'place' || data.action === 'dual_arm_place') && (
          <div style={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between' }}>
            <span style={{ color: C.textDim, fontWeight: 600 }}>Pos [X, Y]:</span>
            <div style={{ display: 'flex', gap: 4 }}>
              <input
                type="number"
                step="0.05"
                value={data.x ?? 0.0}
                onChange={(e) => updateField('x', parseFloat(e.target.value) || 0)}
                style={{
                  width: 52,
                  background: C.inputBg,
                  border: `1px solid ${C.inputBorder}`,
                  borderRadius: 4,
                  color: C.inputText,
                  fontSize: 11,
                  textAlign: 'center',
                  padding: '2px 3px',
                  fontFamily: monoFont,
                  outline: 'none',
                }}
                title="X Coordinate"
              />
              <input
                type="number"
                step="0.05"
                value={data.y ?? (data.action === 'dual_arm_place' ? 0.25 : 0.0)}
                onChange={(e) => updateField('y', parseFloat(e.target.value) || 0)}
                style={{
                  width: 52,
                  background: C.inputBg,
                  border: `1px solid ${C.inputBorder}`,
                  borderRadius: 4,
                  color: C.inputText,
                  fontSize: 11,
                  textAlign: 'center',
                  padding: '2px 3px',
                  fontFamily: monoFont,
                  outline: 'none',
                }}
                title="Y Coordinate"
              />
            </div>
          </div>
        )}

        {/* Circular Wave Trajectory Parameters */}
        {data.action === 'dual_arm_circle' && (
          <div style={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between' }}>
            <span style={{ color: C.textDim, fontWeight: 600 }}>Plane/Rad:</span>
            <div style={{ display: 'flex', gap: 4 }}>
              <select
                value={data.plane || 'XY'}
                onChange={(e) => updateField('plane', e.target.value)}
                style={{
                  background: C.inputBg,
                  border: `1px solid ${C.inputBorder}`,
                  borderRadius: 4,
                  color: C.inputText,
                  fontSize: 10.5,
                  padding: '2px 4px',
                  outline: 'none',
                }}
              >
                <option value="XY">XY (Flat)</option>
                <option value="YZ">YZ (Pitch)</option>
                <option value="XZ">XZ (Roll)</option>
              </select>
              <select
                value={data.radius ?? 0.08}
                onChange={(e) => updateField('radius', parseFloat(e.target.value))}
                style={{
                  background: C.inputBg,
                  border: `1px solid ${C.inputBorder}`,
                  borderRadius: 4,
                  color: C.inputText,
                  fontSize: 10.5,
                  padding: '2px 4px',
                  outline: 'none',
                }}
              >
                <option value={0.06}>6 cm</option>
                <option value={0.08}>8 cm</option>
                <option value={0.10}>10 cm</option>
              </select>
            </div>
          </div>
        )}

        {/* Speed Option */}
        <div style={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between' }}>
          <span style={{ color: C.textDim, fontWeight: 600 }}>Speed:</span>
          <select
            value={data.speed || 'fast'}
            onChange={(e) => updateField('speed', e.target.value)}
            style={{
              background: C.inputBg,
              border: `1px solid ${C.inputBorder}`,
              borderRadius: 4,
              color: C.inputText,
              fontSize: 10.5,
              fontWeight: 600,
              padding: '2px 6px',
              outline: 'none',
              cursor: 'pointer',
            }}
          >
            <option value="fast">Fast (Agile 50Hz)</option>
            <option value="normal">Normal</option>
            <option value="slow">Slow (Precision)</option>
          </select>
        </div>
      </div>

      {/* Output Port (Bottom) - Sleek Half-Moon Translucent Port */}
      <Handle
        type="source"
        position={Position.Bottom}
        style={{
          width: 30,
          height: 8,
          bottom: -4,
          borderRadius: '0 0 16px 16px',
          background: color,
          border: `1px solid ${color}`,
          boxShadow: `0 2px 8px ${color}60`,
          cursor: 'crosshair',
          transition: 'all 0.15s ease',
        }}
        title="Output: Drag wire to next step"
      />
    </div>
  );
};

const nodeTypes = {
  taskAction: TaskActionNode,
};

// ─────────────────────────────────────────────────────────────
// Custom Removable Edge Component with Inline Delete Button
// ─────────────────────────────────────────────────────────────
const RemovableEdge = ({
  id,
  sourceX,
  sourceY,
  targetX,
  targetY,
  sourcePosition,
  targetPosition,
  style,
  markerEnd,
}: EdgeProps) => {
  const { setEdges } = useReactFlow();
  const [edgePath, labelX, labelY] = getBezierPath({
    sourceX,
    sourceY,
    sourcePosition,
    targetX,
    targetY,
    targetPosition,
  });

  const onEdgeDeleteClick = (evt: React.MouseEvent) => {
    evt.stopPropagation();
    setEdges((edges) => edges.filter((edge) => edge.id !== id));
  };

  return (
    <>
      <BaseEdge path={edgePath} markerEnd={markerEnd} style={{ ...style, strokeWidth: 2.5 }} />
      <EdgeLabelRenderer>
        <div
          style={{
            position: 'absolute',
            transform: `translate(-50%, -50%) translate(${labelX}px,${labelY}px)`,
            fontSize: 11,
            pointerEvents: 'all',
            zIndex: 1000,
          }}
          className="nodrag nopan"
        >
          <button
            onClick={onEdgeDeleteClick}
            style={{
              width: 20,
              height: 20,
              background: C.hudBg,
              border: '1.5px solid rgba(239, 68, 68, 0.7)',
              color: '#ef4444',
              borderRadius: '50%',
              fontSize: 11,
              fontWeight: 800,
              cursor: 'pointer',
              display: 'flex',
              alignItems: 'center',
              justifyContent: 'center',
              boxShadow: '0 2px 8px rgba(0,0,0,0.6), 0 0 6px rgba(239, 68, 68, 0.3)',
              padding: 0,
              lineHeight: 1,
              transition: 'all 0.15s ease',
            }}
            onMouseEnter={(e) => {
              e.currentTarget.style.background = '#ef4444';
              e.currentTarget.style.color = '#ffffff';
              e.currentTarget.style.transform = 'scale(1.25)';
            }}
            onMouseLeave={(e) => {
              e.currentTarget.style.background = 'var(--hudBg, #18181b)';
              e.currentTarget.style.color = '#ef4444';
              e.currentTarget.style.transform = 'scale(1)';
            }}
            title="Delete this connection (wire)"
          >
            ✕
          </button>
        </div>
      </EdgeLabelRenderer>
    </>
  );
};

const edgeTypes = {
  removable: RemovableEdge,
};

// ─────────────────────────────────────────────────────────────
// Predefined Workflow Templates (Parallel & Serial)
// ─────────────────────────────────────────────────────────────
const TEMPLATES: Record<string, { nodes: Node[]; edges: Edge[] }> = {
  parallel_tower: {
    nodes: [
      // Wavefront Stage 1: 3 Arms Pick Simultaneously in Parallel!
      { id: '1', type: 'taskAction', position: { x: 40, y: 40 }, data: { id: '1', action: 'pick', robot: 'FR3_1', target: 'Block1', speed: 'fast', status: 'idle' } },
      { id: '2', type: 'taskAction', position: { x: 310, y: 40 }, data: { id: '2', action: 'pick', robot: 'FR3_2', target: 'Block4', speed: 'fast', status: 'idle' } },
      { id: '3', type: 'taskAction', position: { x: 580, y: 40 }, data: { id: '3', action: 'pick', robot: 'FR3_3', target: 'Block7', speed: 'fast', status: 'idle' } },

      // Wavefront Stage 2: Sequenced Center Table Placement (protected by mutex)
      { id: '4', type: 'taskAction', position: { x: 40, y: 230 }, data: { id: '4', action: 'place', robot: 'FR3_1', x: 0.0, y: 0.0, speed: 'fast', status: 'idle' } },
      { id: '5', type: 'taskAction', position: { x: 310, y: 410 }, data: { id: '5', action: 'place', robot: 'FR3_2', x: 0.0, y: 0.0, speed: 'fast', status: 'idle' } },
      { id: '6', type: 'taskAction', position: { x: 580, y: 590 }, data: { id: '6', action: 'place', robot: 'FR3_3', x: 0.0, y: 0.0, speed: 'fast', status: 'idle' } },
    ],
    edges: [
      { id: 'e1-4', source: '1', target: '4', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
      { id: 'e2-5', source: '2', target: '5', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
      { id: 'e3-6', source: '3', target: '6', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
      // Mutex serialization for center table: FR3_1 -> FR3_2 -> FR3_3
      { id: 'e4-5', source: '4', target: '5', animated: true, style: { stroke: '#fbbf24', strokeDasharray: '5,5' }, markerEnd: { type: MarkerType.ArrowClosed } },
      { id: 'e5-6', source: '5', target: '6', animated: true, style: { stroke: '#fbbf24', strokeDasharray: '5,5' }, markerEnd: { type: MarkerType.ArrowClosed } },
    ],
  },
  parallel_conveyor: {
    nodes: [
      { id: '1', type: 'taskAction', position: { x: 80, y: 40 }, data: { id: '1', action: 'pick', robot: 'FR3_1', target: 'ConvItem0', speed: 'fast', status: 'idle' } },
      { id: '2', type: 'taskAction', position: { x: 80, y: 220 }, data: { id: '2', action: 'place', robot: 'FR3_1', x: -0.20, y: 0.0, speed: 'fast', status: 'idle' } },
      { id: '3', type: 'taskAction', position: { x: 440, y: 40 }, data: { id: '3', action: 'pick', robot: 'FR3_2', target: 'ConvItem5', speed: 'fast', status: 'idle' } },
      { id: '4', type: 'taskAction', position: { x: 440, y: 220 }, data: { id: '4', action: 'place', robot: 'FR3_2', x: 0.20, y: 0.0, speed: 'fast', status: 'idle' } },
    ],
    edges: [
      { id: 'e1-2', source: '1', target: '2', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
      { id: 'e3-4', source: '3', target: '4', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
    ],
  },
  mode3_deformable_tamp: {
    nodes: [
      { id: '1', type: 'taskAction', position: { x: 100, y: 40 }, data: { id: '1', action: 'pick', robot: 'FR3_1', target: 'SoftSpongeLeft', speed: 'fast', status: 'idle' } },
      { id: '2', type: 'taskAction', position: { x: 440, y: 40 }, data: { id: '2', action: 'pick', robot: 'FR3_2', target: 'SoftPouchRight', speed: 'fast', status: 'idle' } },
      { id: '3', type: 'taskAction', position: { x: 100, y: 210 }, data: { id: '3', action: 'place', robot: 'FR3_1', target: 'SoftSpongeLeft', x: -0.26, y: -0.04, speed: 'fast', status: 'idle' } },
      { id: '4', type: 'taskAction', position: { x: 440, y: 210 }, data: { id: '4', action: 'place', robot: 'FR3_2', target: 'SoftPouchRight', x: 0.26, y: -0.04, speed: 'fast', status: 'idle' } },
      { id: '5', type: 'taskAction', position: { x: 270, y: 380 }, data: { id: '5', action: 'pick', robot: 'FR3_1', target: 'SoftSpongeLeft', speed: 'fast', status: 'idle' } },
      { id: '6', type: 'taskAction', position: { x: 270, y: 550 }, data: { id: '6', action: 'place', robot: 'FR3_1', target: 'SoftSpongeLeft', x: 0.0, y: -0.04, speed: 'fast', status: 'idle' } },
      { id: '7', type: 'taskAction', position: { x: 270, y: 720 }, data: { id: '7', action: 'pick', robot: 'FR3_2', target: 'SoftSpongeLeft', speed: 'fast', status: 'idle' } },
      { id: '8', type: 'taskAction', position: { x: 270, y: 890 }, data: { id: '8', action: 'place', robot: 'FR3_2', target: 'SoftSpongeLeft', x: 0.32, y: 0.06, speed: 'fast', status: 'idle' } },
      { id: '9', type: 'taskAction', position: { x: 270, y: 1060 }, data: { id: '9', action: 'dual_arm_pick', robot: 'FR3_1+FR3_2', target: 'DeformableClothTowel', offset_1: -0.18, offset_2: 0.18, tension_offset: 0.035, speed: 'fast', status: 'idle' } },
      { id: '10', type: 'taskAction', position: { x: 270, y: 1250 }, data: { id: '10', action: 'dual_arm_place', robot: 'FR3_1+FR3_2', target: 'DeformableClothTowel', offset_1: -0.18, offset_2: 0.18, tension_offset: 0.035, x: 0.0, y: -0.24, speed: 'fast', status: 'idle' } },
      { id: '11', type: 'taskAction', position: { x: 270, y: 1420 }, data: { id: '11', action: 'pick', robot: 'FR3_1', target: 'ClothCornerLeft', speed: 'fast', status: 'idle' } },
      { id: '12', type: 'taskAction', position: { x: 270, y: 1590 }, data: { id: '12', action: 'place', robot: 'FR3_1', target: 'ClothCornerLeft', x: 0.08, y: -0.24, speed: 'fast', status: 'idle' } },
      { id: '13', type: 'taskAction', position: { x: 100, y: 1760 }, data: { id: '13', action: 'pick', robot: 'FR3_1', target: 'ShirtSleeveLeft', speed: 'fast', status: 'idle' } },
      { id: '14', type: 'taskAction', position: { x: 440, y: 1760 }, data: { id: '14', action: 'pick', robot: 'FR3_2', target: 'ShirtSleeveRight', speed: 'fast', status: 'idle' } },
      { id: '15', type: 'taskAction', position: { x: 100, y: 1930 }, data: { id: '15', action: 'place', robot: 'FR3_1', target: 'ShirtSleeveLeft', x: -0.05, y: 0.18, speed: 'fast', status: 'idle' } },
      { id: '16', type: 'taskAction', position: { x: 440, y: 1930 }, data: { id: '16', action: 'place', robot: 'FR3_2', target: 'ShirtSleeveRight', x: 0.05, y: 0.18, speed: 'fast', status: 'idle' } },
    ],
    edges: [
      { id: 'e1-3', source: '1', target: '3', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
      { id: 'e2-4', source: '2', target: '4', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
      { id: 'e3-5', source: '3', target: '5', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
      { id: 'e4-5', source: '4', target: '5', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
      { id: 'e5-6', source: '5', target: '6', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
      { id: 'e6-7', source: '6', target: '7', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
      { id: 'e7-8', source: '7', target: '8', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
      { id: 'e8-9', source: '8', target: '9', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
      { id: 'e9-10', source: '9', target: '10', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
      { id: 'e10-11', source: '10', target: '11', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
      { id: 'e11-12', source: '11', target: '12', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
      { id: 'e12-13', source: '12', target: '13', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
      { id: 'e12-14', source: '12', target: '14', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
      { id: 'e13-15', source: '13', target: '15', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
      { id: 'e14-16', source: '14', target: '16', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
    ],
  },
  mode5_dual: {
    nodes: [
      { id: '1', type: 'taskAction', position: { x: 260, y: 40 }, data: { id: '1', action: 'dual_arm_pick', robot: 'FR3_1+FR3_2', target: 'LongBar', speed: 'fast', status: 'idle' } },
      { id: '2', type: 'taskAction', position: { x: 260, y: 210 }, data: { id: '2', action: 'dual_arm_circle', robot: 'FR3_1+FR3_2', plane: 'XY', radius: 0.08, cycles: 1, speed: 'fast', status: 'idle' } },
      { id: '3', type: 'taskAction', position: { x: 260, y: 380 }, data: { id: '3', action: 'dual_arm_place', robot: 'FR3_1+FR3_2', x: 0.0, y: 0.25, speed: 'fast', status: 'idle' } },
    ],
    edges: [
      { id: 'e1-2', source: '1', target: '2', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
      { id: 'e2-3', source: '2', target: '3', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
    ],
  },
  serial_tower: {
    nodes: [
      { id: '1', type: 'taskAction', position: { x: 260, y: 30 }, data: { id: '1', action: 'pick', robot: 'FR3_1', target: 'Block1', speed: 'fast', status: 'idle' } },
      { id: '2', type: 'taskAction', position: { x: 260, y: 190 }, data: { id: '2', action: 'place', robot: 'FR3_1', x: 0.0, y: 0.0, speed: 'fast', status: 'idle' } },
      { id: '3', type: 'taskAction', position: { x: 260, y: 350 }, data: { id: '3', action: 'pick', robot: 'FR3_2', target: 'Block4', speed: 'fast', status: 'idle' } },
      { id: '4', type: 'taskAction', position: { x: 260, y: 510 }, data: { id: '4', action: 'place', robot: 'FR3_2', x: 0.0, y: 0.0, speed: 'fast', status: 'idle' } },
    ],
    edges: [
      { id: 'e1-2', source: '1', target: '2', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
      { id: 'e2-3', source: '2', target: '3', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
      { id: 'e3-4', source: '3', target: '4', animated: true, markerEnd: { type: MarkerType.ArrowClosed } },
    ],
  },
};

interface VisualWorkflowBuilderProps {
  onPublishAction: (actionMsg: any) => Promise<{ success: boolean; message: string }>;
  mode: number;
  isDark?: boolean;
  externalPrompt?: { text: string; seq: number } | null;
  onFlowGenerated?: (summary: string) => void;
}

export default function VisualWorkflowBuilder({
  onPublishAction,
  mode,
  isDark = true,
  externalPrompt = null,
  onFlowGenerated,
}: VisualWorkflowBuilderProps) {
  const initialTemplate = (mode === 3 || mode === 6)
    ? TEMPLATES.mode3_deformable_tamp
    : ((mode === 2 || mode === 5) ? TEMPLATES.mode5_dual : TEMPLATES.parallel_tower);
  const [nodes, setNodes, onNodesChange] = useNodesState(initialTemplate.nodes);
  const [edges, setEdges, onEdgesChange] = useEdgesState(initialTemplate.edges);
  const [isRunning, setIsRunning] = useState(false);
  const [aiPrompt, setAiPrompt] = useState('');
  const [isGenerating, setIsGenerating] = useState(false);
  const [lastGenSummary, setLastGenSummary] = useState<string>('Ready — enter a task prompt above to auto-build workflow blocks with Gemini-4-Hydrogen.');
  const isExecutingRef = useRef(false);
  const copiedNodesRef = useRef<Node[]>([]);
  const prevModeRef = useRef<number>(mode);
  const lastExtSeqRef = useRef<number>(0);

  // Keyboard Copy & Paste (Ctrl+C / Ctrl+V)
  useEffect(() => {
    const handleKeyDown = (e: KeyboardEvent) => {
      const tag = (e.target as HTMLElement)?.tagName?.toLowerCase();
      if (tag === 'input' || tag === 'textarea' || tag === 'select') return;

      if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'c') {
        const selected = nodes.filter((n) => n.selected);
        if (selected.length > 0) {
          copiedNodesRef.current = selected;
        }
      } else if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'v') {
        if (copiedNodesRef.current.length > 0) {
          const newNodes: Node[] = copiedNodesRef.current.map((n, i) => {
            const newId = `${Date.now()}-${i}`;
            return {
              ...n,
              id: newId,
              selected: true,
              position: { x: n.position.x + 35, y: n.position.y + 35 },
              data: {
                ...n.data,
                id: newId,
                status: 'idle',
              },
            };
          });

          setNodes((prev) => [
            ...prev.map((n) => ({ ...n, selected: false })),
            ...newNodes,
          ]);
        }
      }
    };

    window.addEventListener('keydown', handleKeyDown);
    return () => window.removeEventListener('keydown', handleKeyDown);
  }, [nodes, setNodes]);

  // Connect handles
  const onConnect = useCallback(
    (params: Connection) => setEdges((eds) => addEdge({ ...params, animated: true, markerEnd: { type: MarkerType.ArrowClosed } }, eds)),
    [setEdges]
  );

  // Load Template
  const loadTemplate = (key: string) => {
    const t = TEMPLATES[key];
    if (t) {
      setNodes(t.nodes.map((n) => ({ ...n, data: { ...n.data, status: 'idle' } })));
      setEdges(t.edges);
      setIsRunning(false);
    }
  };

  // Add a task node manually (no forced serial edge, staggered horizontally for parallel branches)
  const addNode = (actionType: WorkflowStepData['action']) => {
    const id = `${Date.now()}`;
    const colIdx = nodes.length % 3;
    const rowIdx = Math.floor(nodes.length / 3);
    const xPos = 80 + colIdx * 270;
    const yPos = 50 + rowIdx * 170;

    const defaultRobot = actionType.startsWith('dual_arm')
      ? 'FR3_1+FR3_2'
      : (colIdx === 0 ? 'FR3_1' : (colIdx === 1 ? 'FR3_2' : 'FR3_3'));

    const newNode: Node = {
      id,
      type: 'taskAction',
      position: { x: xPos, y: yPos },
      data: {
        id,
        action: actionType,
        robot: defaultRobot,
        target: actionType.startsWith('dual_arm') ? ((mode === 3 || mode === 6) ? 'DeformableClothTowel' : 'LongBar') : (actionType === 'pick' ? `Block${(nodes.length % 9) + 1}` : undefined),
        x: actionType === 'place' ? 0.0 : undefined,
        y: actionType === 'place' ? 0.0 : (actionType === 'dual_arm_place' ? 0.25 : undefined),
        speed: 'fast',
        radius: actionType === 'dual_arm_circle' ? 0.08 : undefined,
        plane: actionType === 'dual_arm_circle' ? 'XY' : undefined,
        status: 'idle',
      },
    };

    setNodes((prev) => [...prev, newNode]);
  };

  // ─────────────────────────────────────────────────────────────
  // True Parallel DAG Wavefront Execution Engine
  // Concurrently executes independent branches; synchronizes at barriers
  // ─────────────────────────────────────────────────────────────
  const handleExecuteWorkflow = async () => {
    if (isRunning) return;
    if (nodes.length === 0) return;

    setIsRunning(true);
    isExecutingRef.current = true;

    // Reset all nodes to idle
    setNodes((prev) => prev.map((n) => ({ ...n, data: { ...n.data, status: 'idle' } })));

    // Track status of each node
    const statusMap = new Map<string, 'idle' | 'running' | 'success' | 'failed'>();
    nodes.forEach((n) => statusMap.set(n.id, 'idle'));

    // Map parent dependencies (incoming edges)
    const parentsMap = new Map<string, string[]>();
    nodes.forEach((n) => parentsMap.set(n.id, []));
    edges.forEach((e) => {
      parentsMap.get(e.target)?.push(e.source);
    });

    const activeNodePromises = new Map<string, Promise<void>>();

    const executeNode = async (node: Node): Promise<boolean> => {
      const data = node.data as unknown as WorkflowStepData;

      // Construct ROS 2 action payload
      const payload: Record<string, any> = { action: data.action };
      if (data.action === 'pick') {
        payload.robot = data.robot;
        payload.target = data.target;
        payload.speed = data.speed || 'fast';
      } else if (data.action === 'place') {
        payload.robot = data.robot;
        payload.x = data.x ?? 0.0;
        payload.y = data.y ?? 0.0;
        payload.speed = data.speed || 'fast';
      } else if (data.action === 'dual_arm_pick') {
        const targetObj = data.target || ((mode === 3 || mode === 6) ? 'DeformableClothTowel' : 'LongBar');
        const isShirt = targetObj === 'DeformableGarmentShirt';
        const isTowelOrBasket = targetObj === 'DeformableClothTowel' || targetObj === 'FlexibleBasket';
        payload.target = targetObj;
        payload.speed = data.speed || 'fast';
        payload.offset_1 = data.offset_1 ?? (isShirt ? -0.20 : (isTowelOrBasket ? -0.18 : -0.25));
        payload.offset_2 = data.offset_2 ?? (isShirt ? 0.20 : (isTowelOrBasket ? 0.18 : 0.25));
        const defaultTension = (targetObj === 'DeformableClothTowel' || targetObj === 'DeformableGarmentShirt') ? 0.035 : undefined;
        const tensionOffset = data.tension_offset ?? defaultTension;
        if (tensionOffset !== undefined) {
          payload.tension_offset = tensionOffset;
        }
      } else if (data.action === 'dual_arm_circle') {
        payload.radius = data.radius ?? 0.08;
        payload.cycles = data.cycles ?? 1;
        payload.plane = data.plane ?? 'XY';
        payload.speed = data.speed || 'fast';
      } else if (data.action === 'dual_arm_place') {
        payload.x = data.x ?? 0.0;
        payload.y = data.y ?? ((mode === 3 || mode === 6) ? -0.24 : 0.25);
        payload.speed = data.speed || 'fast';
        if (data.offset_1 !== undefined) payload.offset_1 = data.offset_1;
        if (data.offset_2 !== undefined) payload.offset_2 = data.offset_2;
        if (data.tension_offset !== undefined) payload.tension_offset = data.tension_offset;
      } else if (data.action === 'go_home') {
        payload.robot = data.robot;
      }

      // Publish to ROS 2 and await genuine physical execution completion
      try {
        const res = await onPublishAction(payload);
        if (res.success) {
          // 400ms settle delay for physical grasp & state transition stability
          await new Promise((r) => setTimeout(r, 400));
        }
        return Boolean(res.success);
      } catch (err) {
        console.error(`[WORKFLOW] Execution error on node ${node.id}:`, err);
        return false;
      }
    };

    while (isExecutingRef.current) {
      // Find all ready nodes whose dependencies have all completed with 'success'
      const readyNodes = nodes.filter((n) => {
        if (statusMap.get(n.id) !== 'idle') return false;
        const parents = parentsMap.get(n.id) || [];
        return parents.every((pId) => statusMap.get(pId) === 'success');
      });

      // Terminate if nothing is ready and nothing is running
      if (readyNodes.length === 0 && activeNodePromises.size === 0) {
        break;
      }

      // Launch all ready nodes concurrently in parallel!
      for (const node of readyNodes) {
        statusMap.set(node.id, 'running');
        setNodes((prev) =>
          prev.map((n) => (n.id === node.id ? { ...n, data: { ...n.data, status: 'running' } } : n))
        );

        const promise = executeNode(node)
          .then((isSuccess) => {
            activeNodePromises.delete(node.id);
            const finalStatus = isSuccess ? 'success' : 'failed';
            statusMap.set(node.id, finalStatus);
            setNodes((prev) =>
              prev.map((n) => (n.id === node.id ? { ...n, data: { ...n.data, status: finalStatus } } : n))
            );

            if (!isSuccess) {
              console.warn(`[WORKFLOW] Node ${node.id} failed execution. Halting workflow to prevent damage.`);
              isExecutingRef.current = false;
            }
          })
          .catch(() => {
            activeNodePromises.delete(node.id);
            statusMap.set(node.id, 'failed');
            setNodes((prev) =>
              prev.map((n) => (n.id === node.id ? { ...n, data: { ...n.data, status: 'failed' } } : n))
            );
            isExecutingRef.current = false;
          });

        activeNodePromises.set(node.id, promise);
      }

      // Wait for at least one active parallel branch to resolve
      if (activeNodePromises.size > 0) {
        await Promise.race(Array.from(activeNodePromises.values()));
      }
    }

    setIsRunning(false);
    isExecutingRef.current = false;
  };

  const handleStopWorkflow = () => {
    isExecutingRef.current = false;
    setIsRunning(false);
    setNodes((prev) =>
      prev.map((n) =>
        (n.data as unknown as WorkflowStepData).status === 'running'
          ? { ...n, data: { ...n.data, status: 'idle' } }
          : n
      )
    );
  };

  const handleAiGenerate = useCallback(async (promptOverride?: string) => {
    const promptToUse = (promptOverride !== undefined ? promptOverride : aiPrompt).trim();
    if (!promptToUse) return;
    setIsGenerating(true);
    setLastGenSummary(`Synthesizing DAG workflow with Gemini-4-Hydrogen for: "${promptToUse}"...`);

    try {
      const apiBase = (window.location.port === '5173' || window.location.port === '5174') ? 'http://localhost:3001' : '';
      const res = await fetch(`${apiBase}/api/workflow/generate`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ prompt: promptToUse, mode }),
      });
      const respData = await res.json();
      if (respData.ok && respData.data && respData.data.nodes?.length > 0) {
        const genNodes: Node[] = respData.data.nodes.map((n: any, idx: number) => ({
          id: String(n.id ?? idx + 1),
          type: 'taskAction',
          position: { x: Number(n.x_pos ?? (80 + (idx % 3) * 260)), y: Number(n.y_pos ?? (50 + Math.floor(idx / 3) * 180)) },
          data: {
            id: String(n.id ?? idx + 1),
            action: n.action || 'pick',
            robot: n.robot || 'FR3_1',
            target: n.target || n.object_label || 'Block1',
            x: n.x ?? n.target_x ?? 0.0,
            y: n.y ?? n.target_y ?? 0.0,
            offset_1: n.offset_1,
            offset_2: n.offset_2,
            tension_offset: n.tension_offset,
            speed: n.speed || 'fast',
            radius: n.radius ?? 0.08,
            plane: n.plane || 'XY',
            cycles: n.cycles ?? 1,
            status: 'idle',
          },
        }));

        const genEdges: Edge[] = (respData.data.edges || []).map((e: any, idx: number) => ({
          id: `e${e.source}-${e.target}-${idx}`,
          source: String(e.source),
          target: String(e.target),
          type: 'removable',
          animated: true,
          markerEnd: { type: MarkerType.ArrowClosed },
        }));

        setNodes(genNodes);
        setEdges(genEdges);
        const modelUsed = respData.data.model || 'gemini-4-hydrogen';
        const reason = respData.data.reasoning || `Generated ${genNodes.length} workflow blocks and ${genEdges.length} dependency edges.`;
        const summaryMsg = `Built by ${modelUsed} (${genNodes.length} blocks, ${genEdges.length} edges): ${reason}`;
        setLastGenSummary(summaryMsg);
        onFlowGenerated?.(summaryMsg);
        setIsGenerating(false);
        if (promptOverride === undefined) setAiPrompt('');
        return;
      }
    } catch (e) {
      console.warn('Backend workflow generator unavailable, falling back to local template:', e);
    }

    const lower = promptToUse.toLowerCase();
    if (mode === 3 || mode === 6 || lower.includes('deform') || lower.includes('towel') || lower.includes('sponge') || lower.includes('shirt') || lower.includes('tamp')) {
      loadTemplate('mode3_deformable_tamp');
      setLastGenSummary('Loaded 4-Stage Mode 3 Deformable Clothes Folding TAMP workflow blocks.');
    } else if (lower.includes('circle') || lower.includes('wave') || lower.includes('longbar') || lower.includes('mode 2') || lower.includes('mode 5')) {
      loadTemplate('mode5_dual');
      setLastGenSummary('Loaded Dual-Arm LongBar Wave & Place workflow blocks.');
    } else if (lower.includes('conveyor') || lower.includes('stream') || lower.includes('item')) {
      loadTemplate('parallel_conveyor');
      setLastGenSummary('Loaded Parallel Dual-Arm Conveyor Intercept workflow blocks.');
    } else if (lower.includes('serial') || lower.includes('single')) {
      loadTemplate('serial_tower');
      setLastGenSummary('Loaded Serial Tower workflow blocks.');
    } else {
      loadTemplate('parallel_tower');
      setLastGenSummary('Loaded 3-Arm Parallel Tower workflow blocks.');
    }

    setIsGenerating(false);
    if (promptOverride === undefined) setAiPrompt('');
  }, [aiPrompt, mode, loadTemplate, onFlowGenerated, setEdges, setNodes]);

  useEffect(() => {
    if (prevModeRef.current !== mode) {
      prevModeRef.current = mode;
      if (mode === 3 || mode === 6) {
        loadTemplate('mode3_deformable_tamp');
        setLastGenSummary('Switched to Mode 3: Loaded 4-Stage Deformable Clothes Folding TAMP workflow blocks.');
      } else if (mode === 2 || mode === 5) {
        loadTemplate('parallel_conveyor');
        setLastGenSummary('Switched to Mode 2: Loaded 50Hz Real-Time Conveyor Object Following workflow blocks.');
      } else {
        loadTemplate('parallel_tower');
        setLastGenSummary('Switched to Mode 1: Loaded 3-Arm Parallel Tower workflow blocks.');
      }
    }
  }, [mode, loadTemplate]);

  useEffect(() => {
    if (externalPrompt && externalPrompt.seq > lastExtSeqRef.current && externalPrompt.text.trim()) {
      lastExtSeqRef.current = externalPrompt.seq;
      setAiPrompt(externalPrompt.text);
      handleAiGenerate(externalPrompt.text);
    }
  }, [externalPrompt, handleAiGenerate]);

  return (
    <div style={{ display: 'flex', flexDirection: 'column', height: '100%', width: '100%', background: C.bg }}>
      {/* Top Action Toolbar */}
      <div
        style={{
          padding: '10px 14px',
          borderBottom: `1px solid ${C.border}`,
          background: C.glassBg,
          backdropFilter: 'blur(10px)',
          display: 'flex',
          flexWrap: 'wrap',
          alignItems: 'center',
          justifyContent: 'space-between',
          gap: 10,
        }}
      >
        {/* Left: Execution & Palette Buttons */}
        <div style={{ display: 'flex', alignItems: 'center', gap: 8, flexWrap: 'wrap' }}>
          {/* Run Button */}
          <button
            onClick={handleExecuteWorkflow}
            disabled={isRunning}
            style={{
              padding: '6px 14px',
              borderRadius: 8,
              background: isRunning ? 'rgba(16, 185, 129, 0.2)' : 'linear-gradient(135deg, #10b981, #059669)',
              color: isRunning ? '#34d399' : '#fff',
              border: isRunning ? '1px solid rgba(16, 185, 129, 0.4)' : 'none',
              cursor: isRunning ? 'not-allowed' : 'pointer',
              fontWeight: 700,
              fontSize: 12,
              display: 'flex',
              alignItems: 'center',
              gap: 6,
              boxShadow: isRunning ? 'none' : '0 4px 12px rgba(16, 185, 129, 0.4)',
            }}
          >
            {isRunning ? <Zap size={13} className="animate-spin" /> : <Play size={13} fill="#fff" />}
            {isRunning ? 'Running...' : '▶ Run Workflow'}
          </button>

          {/* Dedicated Stop Button (Only active while running) */}
          {isRunning && (
            <button
              onClick={handleStopWorkflow}
              style={{
                padding: '6px 12px',
                borderRadius: 8,
                background: 'linear-gradient(135deg, #ef4444, #dc2626)',
                color: '#fff',
                border: 'none',
                cursor: 'pointer',
                fontWeight: 700,
                fontSize: 12,
                display: 'flex',
                alignItems: 'center',
                gap: 5,
                boxShadow: '0 4px 12px rgba(239, 68, 68, 0.4)',
              }}
              title="Stop workflow execution"
            >
              <Square size={12} fill="#fff" /> Stop
            </button>
          )}

          <div style={{ width: 1, height: 20, background: C.border }} />

          {/* Quick Palette */}
          <span style={{ fontSize: 11, color: C.textDim, fontWeight: 600 }}>Add Step:</span>
          <button
            onClick={() => addNode('pick')}
            style={{ padding: '4px 8px', borderRadius: 6, background: 'rgba(59, 130, 246, 0.15)', color: '#38bdf8', border: '1px solid rgba(59, 130, 246, 0.3)', fontSize: 11, cursor: 'pointer', fontWeight: 600 }}
          >
            + Pick
          </button>
          <button
            onClick={() => addNode('place')}
            style={{ padding: '4px 8px', borderRadius: 6, background: 'rgba(16, 185, 129, 0.15)', color: '#34d399', border: '1px solid rgba(16, 185, 129, 0.3)', fontSize: 11, cursor: 'pointer', fontWeight: 600 }}
          >
            + Place
          </button>
          <button
            onClick={() => addNode('dual_arm_pick')}
            style={{ padding: '4px 8px', borderRadius: 6, background: 'rgba(139, 92, 246, 0.15)', color: '#a78bfa', border: '1px solid rgba(139, 92, 246, 0.3)', fontSize: 11, cursor: 'pointer', fontWeight: 600 }}
          >
            + Dual Pick
          </button>
          <button
            onClick={() => addNode('dual_arm_circle')}
            style={{ padding: '4px 8px', borderRadius: 6, background: 'rgba(236, 72, 153, 0.15)', color: '#f472b6', border: '1px solid rgba(236, 72, 153, 0.3)', fontSize: 11, cursor: 'pointer', fontWeight: 600 }}
          >
            + Circle Wave
          </button>
          <button
            onClick={() => addNode('dual_arm_place')}
            style={{ padding: '4px 8px', borderRadius: 6, background: 'rgba(6, 182, 212, 0.15)', color: '#22d3ee', border: '1px solid rgba(6, 182, 212, 0.3)', fontSize: 11, cursor: 'pointer', fontWeight: 600 }}
          >
            + Dual Place
          </button>
          <button
            onClick={() => addNode('go_home')}
            style={{ padding: '4px 8px', borderRadius: 6, background: 'rgba(107, 114, 128, 0.15)', color: '#9ca3af', border: '1px solid rgba(107, 114, 128, 0.3)', fontSize: 11, cursor: 'pointer', fontWeight: 600 }}
          >
            + Home
          </button>
        </div>

        {/* Right: Template Presets */}
        <div style={{ display: 'flex', alignItems: 'center', gap: 6, flexWrap: 'wrap' }}>
          <span style={{ fontSize: 11, color: C.textDim, fontWeight: 600 }}>Templates:</span>
          <button
            onClick={() => loadTemplate('parallel_tower')}
            style={{ padding: '4px 8px', borderRadius: 6, background: 'rgba(56, 189, 248, 0.1)', color: '#38bdf8', border: '1px solid rgba(56, 189, 248, 0.25)', fontSize: 11, cursor: 'pointer', fontWeight: 600 }}
            title="3 Arms Pick simultaneously in parallel, serialized center placement"
          >
            ⚡ 3-Arm Parallel
          </button>
          <button
            onClick={() => loadTemplate('parallel_conveyor')}
            style={{ padding: '4px 8px', borderRadius: 6, background: 'rgba(16, 185, 129, 0.1)', color: '#34d399', border: '1px solid rgba(16, 185, 129, 0.25)', fontSize: 11, cursor: 'pointer', fontWeight: 600 }}
            title="Left and Right arms pick conveyor items simultaneously in parallel"
          >
            ⚡ Parallel Conveyor
          </button>
          <button
            onClick={() => loadTemplate('mode3_deformable_tamp')}
            style={{ padding: '4px 8px', borderRadius: 6, background: 'rgba(139, 92, 246, 0.12)', color: '#c4b5fd', border: '1px solid rgba(139, 92, 246, 0.3)', fontSize: 11, cursor: 'pointer', fontWeight: 600 }}
            title="4-Stage Mode 3 Deformable Clothes Folding TAMP (Sponge/Pouch, Handover, Towel Unfold, Sleeve Fold)"
          >
            👕 Clothes Folding TAMP
          </button>
          <button
            onClick={() => loadTemplate('mode5_dual')}
            style={{ padding: '4px 8px', borderRadius: 6, background: 'rgba(236, 72, 153, 0.1)', color: '#f472b6', border: '1px solid rgba(236, 72, 153, 0.25)', fontSize: 11, cursor: 'pointer', fontWeight: 600 }}
            title="Coordinated dual-arm LongBar pick, wave, and place"
          >
            🌊 Dual Wave
          </button>
          <button
            onClick={() => loadTemplate('serial_tower')}
            style={{ padding: '4px 8px', borderRadius: 6, background: 'rgba(255,255,255,0.04)', color: C.textDim, border: `1px solid ${C.border}`, fontSize: 11, cursor: 'pointer' }}
            title="Classic single-arm serialized tower"
          >
            📐 Serial Tower
          </button>
          <button
            onClick={() => { setNodes([]); setEdges([]); }}
            style={{ padding: '4px 6px', borderRadius: 6, background: 'rgba(239, 68, 68, 0.1)', color: '#ef4444', border: '1px solid rgba(239, 68, 68, 0.3)', fontSize: 11, cursor: 'pointer' }}
            title="Clear all nodes"
          >
            <Trash2 size={12} />
          </button>
        </div>
      </div>

      {/* Natural Language Prompt to Workflow Bar */}
      <div
        style={{
          padding: '8px 14px',
          background: C.subCardBg,
          borderBottom: `1px solid ${C.border}`,
          display: 'flex',
          alignItems: 'center',
          gap: 10,
        }}
      >
        <Sparkles size={14} color="#a78bfa" />
        <input
          type="text"
          value={aiPrompt}
          onChange={(e) => setAiPrompt(e.target.value)}
          onKeyDown={(e) => e.key === 'Enter' && handleAiGenerate()}
          placeholder="Describe workflow to generate blocks (e.g. 'Build 3-layer tower' or 'Mode 2 LongBar wave and place')..."
          style={{
            flex: 1,
            background: 'transparent',
            border: 'none',
            color: C.text,
            fontSize: 12,
            outline: 'none',
          }}
        />
        <button
          onClick={() => handleAiGenerate()}
          disabled={isGenerating || !aiPrompt.trim()}
          style={{
            padding: '4px 10px',
            borderRadius: 6,
            background: 'linear-gradient(135deg, #8b5cf6, #7c3aed)',
            color: '#fff',
            border: 'none',
            cursor: aiPrompt.trim() ? 'pointer' : 'default',
            fontSize: 11,
            fontWeight: 600,
            opacity: aiPrompt.trim() ? 1 : 0.5,
          }}
        >
          {isGenerating ? 'Building with Gemini-4-Hydrogen...' : '✨ Auto-Build Flow (Gemini-4-Hydrogen)'}
        </button>
      </div>
      {lastGenSummary && (
        <div
          style={{
            padding: '4px 14px',
            background: 'rgba(139, 92, 246, 0.08)',
            borderBottom: `1px solid ${C.border}`,
            fontSize: 11,
            color: '#c4b5fd',
            display: 'flex',
            alignItems: 'center',
            gap: 6,
          }}
        >
          <span>🦾</span>
          <span style={{ overflow: 'hidden', textOverflow: 'ellipsis', whiteSpace: 'nowrap' }}>{lastGenSummary}</span>
        </div>
      )}

      {/* Visual Canvas */}
      <div style={{ flex: 1, position: 'relative', width: '100%', height: '100%', background: C.canvasBg }}>
        <ReactFlow
          nodes={nodes}
          edges={edges}
          onNodesChange={onNodesChange}
          onEdgesChange={onEdgesChange}
          onConnect={onConnect}
          nodeTypes={nodeTypes}
          edgeTypes={edgeTypes}
          defaultEdgeOptions={{ type: 'removable', animated: true }}
          connectionRadius={40}
          deleteKeyCode={['Backspace', 'Delete']}
          nodesDraggable={true}
          nodesConnectable={true}
          elementsSelectable={true}
          fitView
          minZoom={0.2}
          maxZoom={2.0}
        >
          <Background variant={BackgroundVariant.Dots} gap={16} size={1} color={isDark ? 'rgba(255,255,255,0.06)' : 'rgba(0,0,0,0.08)'} />
          <Controls style={{ background: C.controlsBg, borderColor: C.controlsBorder, color: C.text }} />
          <MiniMap
            style={{ background: C.miniMapBg, borderRadius: 8, border: `1px solid ${C.miniMapBorder}` }}
            nodeColor="#3b82f6"
            maskColor={C.miniMapMask}
          />
        </ReactFlow>
      </div>
    </div>
  );
}
