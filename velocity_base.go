package main

import (
	"context"
	"math"
	"sync"
	"sync/atomic"
	"time"

	"github.com/golang/geo/r3"

	"go.viam.com/rdk/logging"
)

// walker is a robot's velocity-command service: the G1 loco client or the A2
// sport client. A Move lasts about a second, so callers re-send it to keep moving.
type walker interface {
	Move(vx, vy, vyaw float32) error
	StopMove() error
}

// velocityBase implements the motion half of the Viam Base API on top of a
// walker: MoveStraight, Spin, SetPower, SetVelocity, Stop and IsMoving. The
// robot-specific base embeds it and adds DoCommand, Properties and Close.
type velocityBase struct {
	logger logging.Logger
	walker walker

	// maxLinearVel (m/s) and maxAngularVel (rad/s) scale SetPower's -1..1.
	maxLinearVel  float64
	maxAngularVel float64
	// wrapErr explains a refused walk command; nil leaves errors as they are.
	wrapErrFn func(error) error

	mu        sync.Mutex
	moving    atomic.Bool
	cancelCtx context.Context
	cancelFn  context.CancelFunc
}

func newVelocityBase(logger logging.Logger, w walker, maxLinearVel, maxAngularVel float64, wrapErr func(error) error) *velocityBase {
	cancelCtx, cancelFn := context.WithCancel(context.Background())
	return &velocityBase{
		logger:        logger,
		walker:        w,
		maxLinearVel:  maxLinearVel,
		maxAngularVel: maxAngularVel,
		wrapErrFn:     wrapErr,
		cancelCtx:     cancelCtx,
		cancelFn:      cancelFn,
	}
}

func (b *velocityBase) wrapErr(err error) error {
	if err == nil || b.wrapErrFn == nil {
		return err
	}
	return b.wrapErrFn(err)
}

// halt cancels any move in progress and stops the robot, for Close.
func (b *velocityBase) halt() {
	b.mu.Lock()
	b.cancelFn()
	b.mu.Unlock()
	b.walker.StopMove()
}

func (b *velocityBase) MoveStraight(ctx context.Context, distanceMm int, mmPerSec float64, extra map[string]interface{}) error {
	if distanceMm == 0 || mmPerSec == 0 {
		return nil
	}

	speedMps := math.Abs(mmPerSec) / 1000.0
	durationSec := math.Abs(float64(distanceMm)) / math.Abs(mmPerSec)
	direction := 1.0
	if distanceMm < 0 {
		direction = -1.0
	}
	vx := float32(direction * speedMps)

	b.mu.Lock()
	b.cancelFn()
	moveCtx, moveFn := context.WithCancel(context.Background())
	b.cancelCtx = moveCtx
	b.cancelFn = moveFn
	b.mu.Unlock()

	b.moving.Store(true)
	defer b.moving.Store(false)

	deadline := time.Now().Add(time.Duration(durationSec * float64(time.Second)))
	ticker := time.NewTicker(100 * time.Millisecond)
	defer ticker.Stop()

	for time.Now().Before(deadline) {
		select {
		case <-ctx.Done():
			b.walker.StopMove()
			return ctx.Err()
		case <-moveCtx.Done():
			return nil
		case <-ticker.C:
			sent, err := b.refreshMove(moveCtx, vx, 0, 0)
			if !sent {
				return nil
			}
			if err != nil {
				b.walker.StopMove()
				return b.wrapErr(err)
			}
		}
	}

	b.walker.StopMove()
	return nil
}

func (b *velocityBase) Spin(ctx context.Context, angleDeg, degsPerSec float64, extra map[string]interface{}) error {
	if angleDeg == 0 || degsPerSec == 0 {
		return nil
	}

	durationSec := math.Abs(angleDeg) / math.Abs(degsPerSec)
	direction := 1.0
	if angleDeg < 0 {
		direction = -1.0
	}
	vyaw := float32(direction * math.Abs(degsPerSec) * math.Pi / 180.0)

	b.mu.Lock()
	b.cancelFn()
	moveCtx, moveFn := context.WithCancel(context.Background())
	b.cancelCtx = moveCtx
	b.cancelFn = moveFn
	b.mu.Unlock()

	b.moving.Store(true)
	defer b.moving.Store(false)

	deadline := time.Now().Add(time.Duration(durationSec * float64(time.Second)))
	ticker := time.NewTicker(100 * time.Millisecond)
	defer ticker.Stop()

	for time.Now().Before(deadline) {
		select {
		case <-ctx.Done():
			b.walker.StopMove()
			return ctx.Err()
		case <-moveCtx.Done():
			return nil
		case <-ticker.C:
			sent, err := b.refreshMove(moveCtx, 0, 0, vyaw)
			if !sent {
				return nil
			}
			if err != nil {
				b.walker.StopMove()
				return b.wrapErr(err)
			}
		}
	}

	b.walker.StopMove()
	return nil
}

func (b *velocityBase) SetPower(ctx context.Context, linear, angular r3.Vector, extra map[string]interface{}) error {
	vx := float32(linear.X * b.maxLinearVel)
	vy := float32(linear.Y * b.maxLinearVel)
	vyaw := float32(angular.Z * b.maxAngularVel)

	return b.startContinuousMove(vx, vy, vyaw)
}

func (b *velocityBase) SetVelocity(ctx context.Context, linear, angular r3.Vector, extra map[string]interface{}) error {
	// Viam: linear in mm/s, angular in deg/s.
	// Unitree: linear in m/s, angular in rad/s.
	vx := float32(linear.X / 1000.0)
	vy := float32(linear.Y / 1000.0)
	vyaw := float32(angular.Z * math.Pi / 180.0)

	return b.startContinuousMove(vx, vy, vyaw)
}

// startContinuousMove keeps re-issuing Move at ~10Hz until Stop or another
// motion command cancels it. Move itself only lasts 1s, so a single call is
// not enough for Viam's continuous SetPower/SetVelocity semantics.
func (b *velocityBase) startContinuousMove(vx, vy, vyaw float32) error {
	b.mu.Lock()
	b.cancelFn()
	moveCtx, moveFn := context.WithCancel(context.Background())
	b.cancelCtx = moveCtx
	b.cancelFn = moveFn
	b.mu.Unlock()

	if vx == 0 && vy == 0 && vyaw == 0 {
		b.walker.StopMove()
		b.moving.Store(false)
		return nil
	}

	// Bail if Stop already cancelled us before the first Move.
	select {
	case <-moveCtx.Done():
		b.moving.Store(false)
		return nil
	default:
	}

	// Issue the first Move synchronously so callers see failures, and so we
	// can re-StopMove if Stop raced while the RPC was in flight.
	if err := b.walker.Move(vx, vy, vyaw); err != nil {
		b.moving.Store(false)
		return b.wrapErr(err)
	}

	select {
	case <-moveCtx.Done():
		// Stop may have run StopMove before our Move completed; a late Move
		// would restart motion, so halt again.
		b.walker.StopMove()
		b.moving.Store(false)
		return nil
	default:
	}

	b.moving.Store(true)
	// Stop may have cancelled between the check above and Store(true);
	// don't leave IsMoving() stuck true and don't start the refresh loop.
	select {
	case <-moveCtx.Done():
		b.walker.StopMove()
		b.moving.Store(false)
		return nil
	default:
	}

	go func() {
		ticker := time.NewTicker(100 * time.Millisecond)
		defer ticker.Stop()

		for {
			select {
			case <-moveCtx.Done():
				return
			case <-ticker.C:
				sent, err := b.refreshMove(moveCtx, vx, vy, vyaw)
				if !sent {
					return
				}
				if err != nil {
					b.logger.Warnf("continuous move failed: %v", b.wrapErr(err))
				}
			}
		}
	}()
	return nil
}

func (b *velocityBase) Stop(ctx context.Context, extra map[string]interface{}) error {
	// StopMove goes out under b.mu, so no refresh can follow it (see refreshMove).
	b.mu.Lock()
	b.cancelFn()
	b.walker.StopMove()
	b.mu.Unlock()

	b.moving.Store(false)
	return nil
}

// refreshMove re-sends a walk command for a move in progress, unless the move
// was cancelled. A select with both the cancellation and the ticker ready picks
// either, and a Move sent after Stop's StopMove restarts walking for a second
// (each command lasts 1 s). Checking and sending under b.mu, which Stop holds
// while it cancels and stops, rules that out.
func (b *velocityBase) refreshMove(moveCtx context.Context, vx, vy, vyaw float32) (sent bool, err error) {
	b.mu.Lock()
	defer b.mu.Unlock()
	if moveCtx.Err() != nil {
		return false, nil
	}
	return true, b.walker.Move(vx, vy, vyaw)
}

func (b *velocityBase) IsMoving(ctx context.Context) (bool, error) {
	return b.moving.Load(), nil
}
