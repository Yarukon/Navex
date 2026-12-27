using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface.Utility;
using Navex.Core.Jump;
using Navex.Core.World;
using Navex.UI.Debug.Common;

namespace Navex.UI.Views;

internal sealed class JumpPredictionOverlayRenderer
(
    DebugDrawer debugDrawer
)
{
    private const uint COLOR_FEASIBLE       = 0xFF55E86Cu; // Green (ABGR)
    private const uint COLOR_MARGINAL       = 0xFF2CC4F8u; // Amber/Yellow (ABGR)
    private const uint COLOR_INFEASIBLE     = 0xFF5252FFu; // Red (ABGR)
    private const uint COLOR_RUNWAY_FWD     = 0xFFF2D638u; // Cyan
    private const uint COLOR_RUNWAY_BACK    = 0xFFD8964Au; // Steel blue
    private const uint COLOR_CUTOFF_BAR     = 0xFF4268FFu; // Bright orange-red cutoff bar
    private const uint COLOR_TARGET_DISC    = 0x9970E860u; // Outer target disc-overlap zone
    private const uint COLOR_TARGET_CENTER  = 0xEE78FF84u; // Inner target center-support zone
    private const uint COLOR_PRESS_WINDOW   = 0xFFFFE047u; // Bright cyan-gold press window
    private const uint COLOR_GHOST_REQ      = 0xCC7070FFu; // Unreachable theoretical press ring
    private const uint COLOR_FOOT_SUPPORTED = 0xE6FFFFFFu;

    public void Draw
    (
        JumpPredictionSnapshot snapshot
    )
    {
        var plan      = snapshot.Plan;
        var runway    = plan.Runway;
        var candidate = plan.BestCandidate ?? plan.DiagnosticCandidate;
        var radius    = WorldCharacterPhysics.COLLISION_SPHERE_RADIUS;

        var mainColor = plan.OverallFeasibility switch
        {
            JumpCandidateFeasibility.Feasible => COLOR_FEASIBLE,
            JumpCandidateFeasibility.Marginal => COLOR_MARGINAL,
            _                                 => COLOR_INFEASIBLE
        };

        var dirXZ  = runway.DirectionXZ;
        var perpXZ = new Vector3(-dirXZ.Z, 0f, dirXZ.X);

        // 1. Current player foot disc.
        var footColor = !runway.IsCurrentSupported ?
                            COLOR_INFEASIBLE :
                            runway.CurrentDiscOverlap < radius - 0.02f ?
                                COLOR_MARGINAL :
                                COLOR_FOOT_SUPPORTED;
        var footLift = new Vector3(0f, 0.025f, 0f);
        debugDrawer.DrawWorldCircleXZ(snapshot.PlayerFootPos + footLift, radius, footColor, 2);
        debugDrawer.DrawWorldPointFilled(snapshot.PlayerFootPos + footLift, 3.5f, footColor);

        // 2. Ground runway support line (backward + forward) and cliff cutoff bar.
        if (runway.RunwayPoints.Count >= 2)
        {
            for (var i = 1; i < runway.RunwayPoints.Count; ++i)
            {
                var a     = runway.RunwayPoints[i - 1] + footLift;
                var b     = runway.RunwayPoints[i]     + footLift;
                var along = Vector3.Dot((b - runway.Origin) with { Y = 0f }, dirXZ);
                var col   = along >= -0.001f ? COLOR_RUNWAY_FWD : COLOR_RUNWAY_BACK;
                debugDrawer.DrawWorldLine(a, b, col, 3);
            }
        }

        // Front support cutoff T-bar & Rear support cutoff bar.
        var fwdCutoff = runway.ForwardSupportEnd + footLift;
        debugDrawer.DrawWorldLine(fwdCutoff - (perpXZ * 0.48f), fwdCutoff + (perpXZ * 0.48f), COLOR_CUTOFF_BAR, 3);
        debugDrawer.DrawWorldPointFilled(fwdCutoff, 4.0f, COLOR_CUTOFF_BAR);
        debugDrawer.DrawWorldText
        (
            fwdCutoff + (perpXZ * 0.54f) + new Vector3(0f, 0.08f, 0f),
            $"支撑截止 +{runway.ForwardSupportOffset:f2}m (距落点 {runway.ForwardCutoffDistanceToTarget:f2}m)",
            COLOR_CUTOFF_BAR
        );

        if (runway.BackSupportOffset < -0.08f)
        {
            var backCutoff = runway.BackSupportEnd + footLift;
            debugDrawer.DrawWorldLine(backCutoff - (perpXZ * 0.32f), backCutoff + (perpXZ * 0.32f), COLOR_RUNWAY_BACK, 2);
        }

        // 3. Target support zone on destination platform.
        if (runway.HasTargetSupport)
        {
            var targetAnchor = runway.Origin + (dirXZ * runway.DistToTargetXZ);
            DrawPlatformStrip
            (
                new(targetAnchor.X + (dirXZ.X * runway.TargetSupportMinOffset), runway.TargetSurfaceY + 0.02f, targetAnchor.Z + (dirXZ.Z * runway.TargetSupportMinOffset)),
                new(targetAnchor.X + (dirXZ.X * runway.TargetSupportMaxOffset), runway.TargetSurfaceY + 0.02f, targetAnchor.Z + (dirXZ.Z * runway.TargetSupportMaxOffset)),
                perpXZ,
                halfWidth: 0.46f,
                COLOR_TARGET_DISC,
                thickness: 1
            );

            if (runway.TargetCenterMaxOffset >= runway.TargetCenterMinOffset)
            {
                DrawPlatformStrip
                (
                    new(targetAnchor.X + (dirXZ.X * runway.TargetCenterMinOffset), runway.TargetSurfaceY + 0.03f, targetAnchor.Z + (dirXZ.Z * runway.TargetCenterMinOffset)),
                    new(targetAnchor.X + (dirXZ.X * runway.TargetCenterMaxOffset), runway.TargetSurfaceY + 0.03f, targetAnchor.Z + (dirXZ.Z * runway.TargetCenterMaxOffset)),
                    perpXZ,
                    halfWidth: 0.24f,
                    COLOR_TARGET_CENTER,
                    thickness: 2
                );
            }
        }

        // 4. Press window, start candidate, windup roll, and liftoff foot disc.
        if (plan.HasPressWindow)
        {
            var wMin = plan.PressWindowMinPos + new Vector3(0f, 0.04f, 0f);
            var wMax = plan.PressWindowMaxPos + new Vector3(0f, 0.04f, 0f);
            debugDrawer.DrawWorldLine(wMin, wMax, COLOR_PRESS_WINDOW, 4);
            debugDrawer.DrawWorldLine(wMin - (perpXZ * 0.22f), wMin + (perpXZ * 0.22f), COLOR_PRESS_WINDOW, 2);
            debugDrawer.DrawWorldLine(wMax - (perpXZ * 0.22f), wMax + (perpXZ * 0.22f), COLOR_PRESS_WINDOW, 2);
        }

        if (!plan.HasFeasibleCandidate &&
            plan.UnconstrainedPressPos is { } ghostPress &&
            plan.UnconstrainedPressDistToTarget is { } ghostDist &&
            runway.ForwardCutoffDistanceToTarget > ghostDist + 0.05f)
        {
            var gp = ghostPress + footLift;
            debugDrawer.DrawWorldCircleXZ(gp, radius * 0.65f, COLOR_GHOST_REQ, 1);
            debugDrawer.DrawWorldLine(fwdCutoff, gp, COLOR_GHOST_REQ, 1);
            debugDrawer.DrawWorldText(gp + new Vector3(0f, 0.14f, 0f), $"理论按跳点 (~{ghostDist:f2}m, 失支撑)", COLOR_GHOST_REQ);
        }

        if (candidate != null)
        {
            var aimShiftXZ = ((runway.AimTarget - snapshot.StepEnd) with { Y = 0f }).Length();

            if (aimShiftXZ > 0.06f)
            {
                var origEndPt = snapshot.StepEnd + footLift;
                var aimEndPt  = runway.AimTarget + footLift;
                debugDrawer.DrawWorldLine(origEndPt, aimEndPt, COLOR_RUNWAY_FWD, 2);
                debugDrawer.DrawWorldCircleXZ(aimEndPt, 0.14f, COLOR_RUNWAY_FWD, 2);
                debugDrawer.DrawWorldText(aimEndPt + new Vector3(0f, 0.14f, 0f), $"绕障瞄准偏置 {aimShiftXZ:f2}m", COLOR_RUNWAY_FWD);
            }

            var startDistFromPlayer = ((candidate.StartPos - snapshot.PlayerFootPos) with { Y = 0f }).Length();

            if (startDistFromPlayer > 0.08f)
            {
                var startPt = candidate.StartPos + new Vector3(0f, 0.035f, 0f);
                debugDrawer.DrawWorldCircleXZ(startPt, 0.16f, COLOR_RUNWAY_BACK, 2);
                debugDrawer.DrawWorldLine(snapshot.PlayerFootPos + footLift, startPt, COLOR_RUNWAY_BACK, 2);
                debugDrawer.DrawWorldText(startPt + new Vector3(0f, 0.14f, 0f), $"起跳定位 ({startDistFromPlayer:f2}m)", COLOR_RUNWAY_BACK);
            }

            var pressPt   = candidate.PressPos   + new Vector3(0f, 0.045f, 0f);
            var liftoffPt = candidate.LiftoffPos + new Vector3(0f, 0.045f, 0f);

            debugDrawer.DrawWorldPointFilled(pressPt, 4.5f, COLOR_PRESS_WINDOW);
            debugDrawer.DrawWorldLine(pressPt, liftoffPt, mainColor, 3);
            debugDrawer.DrawWorldCircleXZ(liftoffPt, radius, mainColor, 2);
            debugDrawer.DrawWorldPointFilled(liftoffPt, 3.5f, mainColor);

            // 5. Discrete collision-sphere center trajectory.
            var traj = candidate.TrajectorySphereCenters;

            if (traj.Count >= 2)
            {
                var apexIdx = 0;
                var maxY    = float.MinValue;

                for (var i = 0; i < traj.Count; ++i)
                {
                    if (traj[i].Y > maxY)
                    {
                        maxY    = traj[i].Y;
                        apexIdx = i;
                    }

                    if (i > 0)
                        debugDrawer.DrawWorldLine(traj[i - 1], traj[i], mainColor, 3);

                    debugDrawer.DrawWorldPointFilled(traj[i], 2.4f, mainColor);
                }

                // Draw collision sphere outline at apex (or collision block check).
                debugDrawer.DrawWorldSphere(traj[apexIdx], radius, (mainColor & 0x00FFFFFFu) | 0x88000000u, 1);

                // Vertical stem connecting press/liftoff/landing foot points to sphere centers.
                debugDrawer.DrawWorldLine(pressPt,   traj[0],  0x66FFFFFFu, 1);
                debugDrawer.DrawWorldLine(liftoffPt, traj[Math.Min(1, traj.Count - 1)], 0x66FFFFFFu, 1);
                debugDrawer.DrawWorldLine(candidate.PredictedLandingPos + footLift, traj[^1], 0x66FFFFFFu, 1);
            }

            // 6. Predicted landing range band & landing foot disc.
            var landNear = candidate.LandingNearPos      + new Vector3(0f, 0.04f, 0f);
            var landFar  = candidate.LandingFarPos       + new Vector3(0f, 0.04f, 0f);
            var landNom  = candidate.PredictedLandingPos + new Vector3(0f, 0.045f, 0f);

            debugDrawer.DrawWorldLine(landNear, landFar, mainColor, 4);
            debugDrawer.DrawWorldLine(landNear - (perpXZ * 0.28f), landNear + (perpXZ * 0.28f), mainColor, 2);
            debugDrawer.DrawWorldLine(landFar  - (perpXZ * 0.28f), landFar  + (perpXZ * 0.28f), mainColor, 2);
            debugDrawer.DrawWorldCircleXZ(landNom, radius, mainColor, 2);
            debugDrawer.DrawWorldPointFilled(landNom, 4.5f, mainColor);
        }

        DrawFloatingDiagnosticsCard(snapshot, candidate, mainColor);
    }

    private void DrawPlatformStrip
    (
        Vector3 start,
        Vector3 end,
        Vector3 perpXZ,
        float   halfWidth,
        uint    color,
        int     thickness
    )
    {
        var w  = perpXZ * halfWidth;
        var p0 = start - w;
        var p1 = start + w;
        var p2 = end   + w;
        var p3 = end   - w;
        debugDrawer.DrawWorldLine(p0, p1, color, thickness);
        debugDrawer.DrawWorldLine(p1, p2, color, thickness);
        debugDrawer.DrawWorldLine(p2, p3, color, thickness);
        debugDrawer.DrawWorldLine(p3, p0, color, thickness);
    }

    private void DrawFloatingDiagnosticsCard
    (
        JumpPredictionSnapshot snapshot,
        JumpTakeoffCandidate?  candidate,
        uint                   accentColor
    )
    {
        var scale    = ImGuiHelpers.GlobalScale;
        var plan     = snapshot.Plan;
        var runway   = plan.Runway;
        var anchor3D = snapshot.PlayerFootPos + new Vector3(0f, WorldCharacterPhysics.CHARACTER_HEIGHT + 0.35f, 0f);

        Vector2 cardPos;

        if (debugDrawer.TryWorldToScreen(anchor3D, out var screenAnchor))
        {
            cardPos = screenAnchor + new Vector2(26f * scale, -36f * scale);
        }
        else
        {
            var vp = ImGuiHelpers.MainViewport;
            cardPos = vp.Pos + new Vector2(24f * scale, 90f * scale);
        }

        var feasLabel = plan.OverallFeasibility switch
        {
            JumpCandidateFeasibility.Feasible => "可行",
            JumpCandidateFeasibility.Marginal => "临界",
            _                                 => "不可行"
        };

        var stateLabel = snapshot.VisualState switch
        {
            JumpControllerVisualState.Preview           => "预览",
            JumpControllerVisualState.Waiting           => "等待",
            JumpControllerVisualState.Turning           => "转向",
            JumpControllerVisualState.Repositioning     => "助跑定位",
            JumpControllerVisualState.ApproachingWindow => "推进起跳",
            JumpControllerVisualState.Launching         => "即将起跳",
            JumpControllerVisualState.Airborne          => "滞空",
            JumpControllerVisualState.LandingConfirm    => "落地确认",
            JumpControllerVisualState.Blocked           => "受阻拦截",
            _                                           => snapshot.VisualState.ToString()
        };

        var distToWindowText = plan.HasPressWindow ?
                                   (snapshot.PlayerFootPos == runway.Origin && plan.PressWindowMinOffset <= 0f && plan.PressWindowMaxOffset >= 0f ?
                                        "0.00 m (已在窗口内)" :
                                        $"{(plan.PressWindowMinOffset > 0f ? plan.PressWindowMinOffset : plan.PressWindowMaxOffset):+0.00;-0.00;0.00} m") :
                                   "—";

        Span<string> lines =
        [
            $"步骤 #{snapshot.StepIndex + 1:D2} 跳跃预测  [{feasLabel}] · 状态：{stateLabel}",
            $"实时速度：{snapshot.CurrentSpeed:f2} m/s  |  帧长：{snapshot.FrameDeltaSeconds * 1000f:f1} ms  |  偏角：{snapshot.YawErrorDegrees:f1}°",
            $"地面支撑：前 +{runway.ForwardSupportOffset:f2} m (截止距落点 {runway.ForwardCutoffDistanceToTarget:f2} m)  |  后 {runway.BackSupportOffset:f2} m",
            candidate != null ?
                $"到起跳窗口：{distToWindowText}  |  需速：{candidate.RequiredPressSpeed:f2}→{candidate.PredictedLiftoffSpeed:f2} m/s  |  前摇滑行：{candidate.WindupDisplacement:f2} m" :
                $"到起跳窗口：{distToWindowText}",
            candidate != null ?
                $"预计落点：<{candidate.PredictedLandingPos.X:f2}, {candidate.PredictedLandingPos.Y:f2}, {candidate.PredictedLandingPos.Z:f2}>  (离地余量 {candidate.LiftoffSupportMargin:+0.00;-0.00;+0.00}m / 落地余量 {candidate.LandingMargin:+0.00;-0.00;+0.00}m{(candidate.UsesBackstop ? " · 贴墙止挡" : "")})" :
                $"目标落点：<{snapshot.StepEnd.X:f2}, {snapshot.StepEnd.Y:f2}, {snapshot.StepEnd.Z:f2}>",
            !string.IsNullOrEmpty(plan.FailureReason) ?
                $"失败原因：{plan.FailureReason}" :
                $"控制器：{snapshot.StatusDetail}"
        ];

        var padX   = 10f * scale;
        var padY   = 8f  * scale;
        var lineH  = ImGui.GetTextLineHeight() + (3f * scale);
        var maxW   = 0f;

        foreach (var line in lines)
            maxW = MathF.Max(maxW, ImGui.CalcTextSize(line).X);

        var cardSize = new Vector2(maxW + (padX * 2f), (lines.Length * lineH) + (padY * 2f));
        var vpMin    = ImGuiHelpers.MainViewport.Pos;
        var vpMax    = vpMin + ImGuiHelpers.MainViewport.Size;
        cardPos.X = Math.Clamp(cardPos.X, vpMin.X + 8f, MathF.Max(vpMin.X + 8f, vpMax.X - cardSize.X - 8f));
        cardPos.Y = Math.Clamp(cardPos.Y, vpMin.Y + 8f, MathF.Max(vpMin.Y + 8f, vpMax.Y - cardSize.Y - 8f));

        var dl = ImGui.GetForegroundDrawList();
        dl.AddRectFilled(cardPos, cardPos + cardSize, 0xDC181A20u, 6f * scale);
        dl.AddRect(cardPos, cardPos + cardSize, accentColor, 6f * scale, ImDrawFlags.None, 1.5f);
        dl.AddRectFilled(cardPos, new(cardPos.X + (4f * scale), cardPos.Y + cardSize.Y), accentColor, 6f * scale);

        for (var i = 0; i < lines.Length; ++i)
        {
            var col = i switch
            {
                0                                                    => accentColor,
                5 when !string.IsNullOrEmpty(plan.FailureReason)     => COLOR_INFEASIBLE,
                _                                                    => 0xF2F3F5F7u
            };
            dl.AddText(new(cardPos.X + padX + (3f * scale), cardPos.Y + padY + (i * lineH)), col, lines[i]);
        }
    }
}
