"""Slow-Fast Dual-System VLA/VLM Closed-Loop Driving + Physical Safety Shield.

Architecture:
    Slow System (1-5 Hz async thread): Multimodal VLM/VLA consumes front camera
        RGB + compact scene context + mission prompt and outputs structured
        intent, Chain-of-Thought reasoning, target speed/lane and waypoints.
    Fast System (20-50 Hz synchronous): Compensates slow-system latency via
        exact SE(2) ego-motion transform, tracks the proposed trajectory, and
        projects controls through a hard Physical Safety Shield (Longitudinal
        TTC/RSS CBF + Lateral Boundary/Obstacle CBF + Kamm Friction Circle).
"""
