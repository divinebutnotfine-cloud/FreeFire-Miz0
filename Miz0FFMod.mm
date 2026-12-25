#import <UIKit/UIKit.h>
#import <QuartzCore/QuartzCore.h>
#import <CoreGraphics/CoreGraphics.h>
#include <mach/mach.h>
#include <mach-o/dyld.h>
#include <cstring>
#include <cmath>
#include <cstdint>
#include <algorithm>
#include "Offsets.h"

// ============================================================================
// SELLABLE LICENSE CONFIG
// Set kRequireLicenseKey = YES and point kAuthEndpointURL to your Vercel /
// Cloudflare Worker endpoint when you are ready to sell keys.
// Expected JSON response: {"valid":true,"expires":"2027-01-25","tier":"VIP"}
// ============================================================================
static BOOL const      kRequireLicenseKey = NO;
static NSString *const kAuthEndpointURL   = @"https://your-api.vercel.app/api/verify";
static NSString *const kModVersion        = @"v2.0 PRO";

struct Vec3 { float x, y, z; };
struct Quat { float x, y, z, w; };
struct Mat4 { float m[16]; };

static constexpr NSInteger kMaxLabels        = 28;
static constexpr float     kFallbackHeight   = 1.72f;
static constexpr float     kHeadHeightOffset = 1.56f;

static uintptr_t FindUnityBase(void) {
    uint32_t count = _dyld_image_count();
    for (uint32_t i = 0; i < count; i++) {
        const char *name = _dyld_get_image_name(i);
        if (name && strstr(name, "UnityFramework") != nullptr) {
            return (uintptr_t)_dyld_get_image_header(i);
        }
    }
    return (uintptr_t)_dyld_get_image_header(0);
}

template <typename T>
static bool SafeRead(uintptr_t addr, T &out) {
    if (addr < 0x100000000ULL || addr > 0x0000FFFFFFFFFFFFULL) return false;
    vm_size_t outSize = sizeof(T);
    kern_return_t kr = vm_read_overwrite(
        mach_task_self(),
        (vm_address_t)addr,
        (vm_size_t)sizeof(T),
        (vm_address_t)&out,
        &outSize
    );
    return (kr == KERN_SUCCESS && outSize == sizeof(T));
}

template <typename T>
static bool SafeWrite(uintptr_t addr, const T &val) {
    if (addr < 0x100000000ULL || addr > 0x0000FFFFFFFFFFFFULL) return false;
    kern_return_t kr = vm_write(
        mach_task_self(),
        (vm_address_t)addr,
        (vm_offset_t)&val,
        (mach_msg_type_number_t)sizeof(T)
    );
    return (kr == KERN_SUCCESS);
}

static Quat QuatLookRotation(Vec3 forward) {
    float len = sqrtf(forward.x * forward.x + forward.y * forward.y + forward.z * forward.z);
    if (len < 1e-6f) return {0, 0, 0, 1};
    Vec3 f = { forward.x / len, forward.y / len, forward.z / len };

    Vec3 r = { f.z, 0.0f, -f.x };
    float rLen = sqrtf(r.x * r.x + r.z * r.z);
    if (rLen < 1e-6f) {
        r = { 1.0f, 0.0f, 0.0f };
    } else {
        r.x /= rLen; r.z /= rLen;
    }

    Vec3 u = {
        f.y * r.z - f.z * r.y,
        f.z * r.x - f.x * r.z,
        f.x * r.y - f.y * r.x
    };

    float m00 = r.x, m01 = u.x, m02 = f.x;
    float m10 = r.y, m11 = u.y, m12 = f.y;
    float m20 = r.z, m21 = u.z, m22 = f.z;

    float trace = m00 + m11 + m22;
    Quat q{};
    if (trace > 0.0f) {
        float s = sqrtf(trace + 1.0f) * 2.0f;
        q.w = 0.25f * s;
        q.x = (m21 - m12) / s;
        q.y = (m02 - m20) / s;
        q.z = (m10 - m01) / s;
    } else if (m00 > m11 && m00 > m22) {
        float s = sqrtf(1.0f + m00 - m11 - m22) * 2.0f;
        q.w = (m21 - m12) / s;
        q.x = 0.25f * s;
        q.y = (m01 + m10) / s;
        q.z = (m02 + m20) / s;
    } else if (m11 > m22) {
        float s = sqrtf(1.0f + m11 - m00 - m22) * 2.0f;
        q.w = (m02 - m20) / s;
        q.x = (m01 + m10) / s;
        q.y = 0.25f * s;
        q.z = (m12 + m21) / s;
    } else {
        float s = sqrtf(1.0f + m22 - m00 - m11) * 2.0f;
        q.w = (m10 - m01) / s;
        q.x = (m02 + m20) / s;
        q.y = (m12 + m21) / s;
        q.z = 0.25f * s;
    }
    return q;
}

static Quat QuatSmoothStep(Quat a, Quat b, float smooth) {
    float t = 1.0f / std::max(1.0f, smooth);
    float dot = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    if (dot < 0.0f) {
        b.x = -b.x; b.y = -b.y; b.z = -b.z; b.w = -b.w;
    }
    Quat res = {
        a.x + (b.x - a.x) * t,
        a.y + (b.y - a.y) * t,
        a.z + (b.z - a.z) * t,
        a.w + (b.w - a.w) * t
    };
    float len = sqrtf(res.x * res.x + res.y * res.y + res.z * res.z + res.w * res.w);
    if (len > 1e-6f) {
        res.x /= len; res.y /= len; res.z /= len; res.w /= len;
    }
    return res;
}

static bool WorldToScreen(Vec3 world, const Mat4 &mat, CGSize screen, CGPoint &outPt) {
    float w = world.x * mat.m[3] + world.y * mat.m[7] + world.z * mat.m[11] + mat.m[15];
    if (w < 0.01f) return false;

    float x = world.x * mat.m[0] + world.y * mat.m[4] + world.z * mat.m[8]  + mat.m[12];
    float y = world.x * mat.m[1] + world.y * mat.m[5] + world.z * mat.m[9]  + mat.m[13];

    float invW = 1.0f / w;
    outPt.x = (screen.width  * 0.5f) * (1.0f + x * invW);
    outPt.y = (screen.height * 0.5f) * (1.0f - y * invW);
    return true;
}

static UIView *CreateSecureContainer(CGRect frame, BOOL interactive) {
    UITextField *tf = [[UITextField alloc] initWithFrame:frame];
    tf.secureTextEntry = YES;
    tf.userInteractionEnabled = NO;
    [tf layoutIfNeeded];

    UIView *secureView = tf.subviews.firstObject;
    if (secureView) {
        for (UIView *sub in [secureView.subviews copy]) {
            [sub removeFromSuperview];
        }
        secureView.frame = frame;
        secureView.backgroundColor = UIColor.clearColor;
        secureView.userInteractionEnabled = interactive;
        return secureView;
    }

    UIView *fallback = [[UIView alloc] initWithFrame:frame];
    fallback.backgroundColor = UIColor.clearColor;
    fallback.userInteractionEnabled = interactive;
    return fallback;
}

static void AppendCornerBox(UIBezierPath *path, CGRect r) {
    CGFloat cw = r.size.width * 0.28f;
    CGFloat ch = r.size.height * 0.22f;
    CGFloat x1 = CGRectGetMinX(r), y1 = CGRectGetMinY(r);
    CGFloat x2 = CGRectGetMaxX(r), y2 = CGRectGetMaxY(r);

    [path moveToPoint:CGPointMake(x1, y1 + ch)];
    [path addLineToPoint:CGPointMake(x1, y1)];
    [path addLineToPoint:CGPointMake(x1 + cw, y1)];

    [path moveToPoint:CGPointMake(x2 - cw, y1)];
    [path addLineToPoint:CGPointMake(x2, y1)];
    [path addLineToPoint:CGPointMake(x2, y1 + ch)];

    [path moveToPoint:CGPointMake(x1, y2 - ch)];
    [path addLineToPoint:CGPointMake(x1, y2)];
    [path addLineToPoint:CGPointMake(x1 + cw, y2)];

    [path moveToPoint:CGPointMake(x2 - cw, y2)];
    [path addLineToPoint:CGPointMake(x2, y2)];
    [path addLineToPoint:CGPointMake(x2, y2 - ch)];
}

@interface Miz0FFProController : NSObject
@property (nonatomic, weak)   UIWindow *hostWindow;
@property (nonatomic, strong) UIView *espSecureHost;
@property (nonatomic, strong) UIView *espNormalHost;
@property (nonatomic, strong) UIView *espCanvas;

@property (nonatomic, strong) UIView *pillContainer;
@property (nonatomic, strong) UIButton *pillButton;
@property (nonatomic, strong) UIView *menuContainer;
@property (nonatomic, strong) UIVisualEffectView *menuCard;
@property (nonatomic, strong) UIView *authContainer;
@property (nonatomic, strong) UITextField *keyField;
@property (nonatomic, strong) UILabel *authStatusLabel;

@property (nonatomic, strong) UIView *espTabView;
@property (nonatomic, strong) UIView *headTabView;
@property (nonatomic, strong) UIView *sysTabView;

@property (nonatomic, strong) UILabel *modeBadge;
@property (nonatomic, strong) UILabel *hudBadge;
@property (nonatomic, strong) UILabel *distValueLabel;
@property (nonatomic, strong) UILabel *fovValueLabel;
@property (nonatomic, strong) UILabel *smoothValueLabel;
@property (nonatomic, strong) UILabel *headTuneLabel;
@property (nonatomic, strong) UILabel *licenseInfoLabel;

@property (nonatomic, strong) CAShapeLayer *playerBoxLayer;
@property (nonatomic, strong) CAShapeLayer *botBoxLayer;
@property (nonatomic, strong) CAShapeLayer *headLayer;
@property (nonatomic, strong) CAShapeLayer *lineLayer;
@property (nonatomic, strong) CAShapeLayer *fovLayer;
@property (nonatomic, strong) CAShapeLayer *hpBgLayer;
@property (nonatomic, strong) CAShapeLayer *hpHighLayer;
@property (nonatomic, strong) CAShapeLayer *hpMidLayer;
@property (nonatomic, strong) CAShapeLayer *hpLowLayer;
@property (nonatomic, strong) NSArray<CATextLayer *> *distLabels;

@property (nonatomic, strong) CADisplayLink *displayLink;
@property (nonatomic, assign) uintptr_t unityBase;

// Auth State
@property (nonatomic, assign) BOOL isUnlocked;
@property (nonatomic, copy)   NSString *licenseExpiry;
@property (nonatomic, copy)   NSString *deviceHWID;

// ESP Settings
@property (nonatomic, assign) BOOL espEnabled;
@property (nonatomic, assign) BOOL cornerBoxes;
@property (nonatomic, assign) BOOL snaplines;
@property (nonatomic, assign) BOOL healthBars;
@property (nonatomic, assign) BOOL showDistance;
@property (nonatomic, assign) float maxDistanceMeters;

// Headshot-Only Settings
@property (nonatomic, assign) BOOL headAimEnabled;
@property (nonatomic, assign) BOOL aimOnlyWhenFiring;
@property (nonatomic, assign) BOOL aimIgnoreKnocked;
@property (nonatomic, assign) BOOL aimIgnoreBots;
@property (nonatomic, assign) BOOL showFovRing;
@property (nonatomic, assign) float aimFovRadius;
@property (nonatomic, assign) float aimSmoothness;
@property (nonatomic, assign) float headYTune;

// System Settings
@property (nonatomic, assign) BOOL streamHide;
@property (nonatomic, assign) BOOL smooth60Fps;
@property (nonatomic, assign) BOOL demoPreview;
@end

@implementation Miz0FFProController

+ (UIWindow *)activeKeyWindow {
    for (UIScene *scene in UIApplication.sharedApplication.connectedScenes) {
        if (scene.activationState != UISceneActivationStateForegroundActive) continue;
        if (![scene isKindOfClass:[UIWindowScene class]]) continue;
        UIWindowScene *ws = (UIWindowScene *)scene;
        for (UIWindow *w in ws.windows) {
            if (w.isKeyWindow) return w;
        }
        if (ws.windows.firstObject) return ws.windows.firstObject;
    }
    return nil;
}

- (UIColor *)accentBlue {
    return [UIColor colorWithRed:0.22 green:0.74 blue:0.97 alpha:1.0]; // #38BDF8
}

- (UIColor *)accentCrimson {
    return [UIColor colorWithRed:0.96 green:0.25 blue:0.37 alpha:1.0]; // #F43F5E
}

- (void)hapticTick {
    UIImpactFeedbackGenerator *gen = [[UIImpactFeedbackGenerator alloc] initWithStyle:UIImpactFeedbackStyleLight];
    [gen impactOccurred];
}

- (void)loadSavedConfig {
    NSUserDefaults *ud = [NSUserDefaults standardUserDefaults];
    BOOL hasSaved = [ud boolForKey:@"miz0_ff_saved_v2"];
    if (!hasSaved) {
        self.espEnabled        = YES;
        self.cornerBoxes       = YES;
        self.snaplines         = YES;
        self.healthBars        = YES;
        self.showDistance      = YES;
        self.maxDistanceMeters = 250.0f;

        self.headAimEnabled    = NO; // Boots read-only until toggled on
        self.aimOnlyWhenFiring = YES;
        self.aimIgnoreKnocked  = YES;
        self.aimIgnoreBots     = NO;
        self.showFovRing       = YES;
        self.aimFovRadius      = 60.0f;
        self.aimSmoothness     = 7.0f;
        self.headYTune         = 0.0f;

        self.streamHide        = YES;
        self.smooth60Fps       = YES;
        self.demoPreview       = (Miz0FFOffsets::MatchStaticPtr == 0x0);
        return;
    }

    self.espEnabled        = [ud boolForKey:@"miz0_ff_esp"];
    self.cornerBoxes       = [ud boolForKey:@"miz0_ff_boxes"];
    self.snaplines         = [ud boolForKey:@"miz0_ff_lines"];
    self.healthBars        = [ud boolForKey:@"miz0_ff_hp"];
    self.showDistance      = [ud boolForKey:@"miz0_ff_dist"];
    self.maxDistanceMeters = [ud floatForKey:@"miz0_ff_maxdist"] ?: 250.0f;

    self.headAimEnabled    = [ud boolForKey:@"miz0_ff_head_aim"];
    self.aimOnlyWhenFiring = [ud boolForKey:@"miz0_ff_fire_only"];
    self.aimIgnoreKnocked  = [ud boolForKey:@"miz0_ff_no_knock"];
    self.aimIgnoreBots     = [ud boolForKey:@"miz0_ff_no_bots"];
    self.showFovRing       = [ud boolForKey:@"miz0_ff_fov_ring"];
    self.aimFovRadius      = [ud floatForKey:@"miz0_ff_fov"] ?: 60.0f;
    self.aimSmoothness     = [ud floatForKey:@"miz0_ff_smooth"] ?: 7.0f;
    self.headYTune         = [ud floatForKey:@"miz0_ff_ytune"];

    self.streamHide        = [ud boolForKey:@"miz0_ff_stream"];
    self.smooth60Fps       = [ud boolForKey:@"miz0_ff_60fps"];
    self.demoPreview       = (Miz0FFOffsets::MatchStaticPtr == 0x0) ? YES : [ud boolForKey:@"miz0_ff_demo"];
}

- (void)saveConfig {
    NSUserDefaults *ud = [NSUserDefaults standardUserDefaults];
    [ud setBool:YES forKey:@"miz0_ff_saved_v2"];
    [ud setBool:self.espEnabled        forKey:@"miz0_ff_esp"];
    [ud setBool:self.cornerBoxes       forKey:@"miz0_ff_boxes"];
    [ud setBool:self.snaplines         forKey:@"miz0_ff_lines"];
    [ud setBool:self.healthBars        forKey:@"miz0_ff_hp"];
    [ud setBool:self.showDistance      forKey:@"miz0_ff_dist"];
    [ud setFloat:self.maxDistanceMeters forKey:@"miz0_ff_maxdist"];

    [ud setBool:self.headAimEnabled    forKey:@"miz0_ff_head_aim"];
    [ud setBool:self.aimOnlyWhenFiring forKey:@"miz0_ff_fire_only"];
    [ud setBool:self.aimIgnoreKnocked  forKey:@"miz0_ff_no_knock"];
    [ud setBool:self.aimIgnoreBots     forKey:@"miz0_ff_no_bots"];
    [ud setBool:self.showFovRing       forKey:@"miz0_ff_fov_ring"];
    [ud setFloat:self.aimFovRadius     forKey:@"miz0_ff_fov"];
    [ud setFloat:self.aimSmoothness    forKey:@"miz0_ff_smooth"];
    [ud setFloat:self.headYTune        forKey:@"miz0_ff_ytune"];

    [ud setBool:self.streamHide        forKey:@"miz0_ff_stream"];
    [ud setBool:self.smooth60Fps       forKey:@"miz0_ff_60fps"];
    [ud setBool:self.demoPreview       forKey:@"miz0_ff_demo"];
    [ud synchronize];
}

- (CAShapeLayer *)makeShapeLayer:(UIColor *)stroke width:(CGFloat)w {
    CAShapeLayer *l = [CAShapeLayer layer];
    l.strokeColor = stroke.CGColor;
    l.fillColor   = UIColor.clearColor.CGColor;
    l.lineWidth   = w;
    l.lineCap     = kCALineCapRound;
    l.lineJoin    = kCALineJoinRound;
    return l;
}

- (void)attach {
    UIWindow *win = [Miz0FFProController activeKeyWindow];
    if (!win) {
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(1.0 * NSEC_PER_SEC)),
                       dispatch_get_main_queue(), ^{ [self attach]; });
        return;
    }

    self.hostWindow = win;
    self.unityBase  = FindUnityBase();
    self.deviceHWID = [[[UIDevice currentDevice] identifierForVendor] UUIDString] ?: @"UNKNOWN-HWID";
    self.isUnlocked = !kRequireLicenseKey;
    self.licenseExpiry = kRequireLicenseKey ? @"Not Activated" : @"DEV BUILD";

    [self loadSavedConfig];

    self.espNormalHost = [[UIView alloc] initWithFrame:win.bounds];
    self.espNormalHost.autoresizingMask = UIViewAutoresizingFlexibleWidth | UIViewAutoresizingFlexibleHeight;
    self.espNormalHost.userInteractionEnabled = NO;
    [win addSubview:self.espNormalHost];

    self.espSecureHost = CreateSecureContainer(win.bounds, NO);
    self.espSecureHost.autoresizingMask = UIViewAutoresizingFlexibleWidth | UIViewAutoresizingFlexibleHeight;
    [win addSubview:self.espSecureHost];

    self.espCanvas = [[UIView alloc] initWithFrame:win.bounds];
    self.espCanvas.autoresizingMask = UIViewAutoresizingFlexibleWidth | UIViewAutoresizingFlexibleHeight;
    self.espCanvas.userInteractionEnabled = NO;
    [self.streamHide ? self.espSecureHost : self.espNormalHost addSubview:self.espCanvas];

    self.playerBoxLayer = [self makeShapeLayer:[self accentCrimson] width:1.6];
    self.botBoxLayer    = [self makeShapeLayer:[self accentBlue] width:1.4];
    self.headLayer      = [self makeShapeLayer:UIColor.whiteColor width:1.4];
    self.lineLayer      = [self makeShapeLayer:[UIColor colorWithWhite:1.0 alpha:0.38] width:0.9];
    self.fovLayer       = [self makeShapeLayer:[UIColor colorWithRed:0.96 green:0.25 blue:0.37 alpha:0.45] width:1.1];
    self.hpBgLayer      = [self makeShapeLayer:[UIColor colorWithWhite:0.0 alpha:0.55] width:3.6];
    self.hpHighLayer    = [self makeShapeLayer:[UIColor colorWithRed:0.13 green:0.77 blue:0.37 alpha:0.95] width:2.2];
    self.hpMidLayer     = [self makeShapeLayer:[UIColor colorWithRed:0.96 green:0.62 blue:0.04 alpha:0.95] width:2.2];
    self.hpLowLayer     = [self makeShapeLayer:[self accentCrimson] width:2.2];

    for (CALayer *l in @[self.fovLayer, self.lineLayer, self.hpBgLayer, self.hpHighLayer,
                         self.hpMidLayer, self.hpLowLayer, self.botBoxLayer, self.playerBoxLayer, self.headLayer]) {
        [self.espCanvas.layer addSublayer:l];
    }

    CGFloat scale = win.windowScene.screen.scale > 0 ? win.windowScene.screen.scale : 2.0;
    NSMutableArray<CATextLayer *> *pool = [NSMutableArray arrayWithCapacity:kMaxLabels];
    for (NSInteger i = 0; i < kMaxLabels; i++) {
        CATextLayer *tl = [CATextLayer layer];
        tl.contentsScale = scale;
        tl.font = (__bridge CFTypeRef)@"Helvetica-Bold";
        tl.fontSize = 10.5;
        tl.alignmentMode = kCAAlignmentCenter;
        tl.foregroundColor = UIColor.whiteColor.CGColor;
        tl.shadowColor = UIColor.blackColor.CGColor;
        tl.shadowOpacity = 0.9;
        tl.shadowRadius = 1.2;
        tl.shadowOffset = CGSizeMake(0, 0.5);
        tl.hidden = YES;
        [self.espCanvas.layer addSublayer:tl];
        [pool addObject:tl];
    }
    self.distLabels = [pool copy];

    self.hudBadge = [[UILabel alloc] initWithFrame:CGRectMake(0, 24, 168, 24)];
    self.hudBadge.center = CGPointMake(win.bounds.size.width * 0.5f, 36.0f);
    self.hudBadge.autoresizingMask = UIViewAutoresizingFlexibleLeftMargin | UIViewAutoresizingFlexibleRightMargin;
    self.hudBadge.backgroundColor = [UIColor colorWithWhite:0.05 alpha:0.80];
    self.hudBadge.textColor = [UIColor colorWithWhite:0.97 alpha:1.0];
    self.hudBadge.font = [UIFont monospacedDigitSystemFontOfSize:11 weight:UIFontWeightSemibold];
    self.hudBadge.textAlignment = NSTextAlignmentCenter;
    self.hudBadge.layer.cornerRadius = 12;
    self.hudBadge.clipsToBounds = YES;
    self.hudBadge.layer.borderWidth = 0.8;
    self.hudBadge.layer.borderColor = [UIColor colorWithWhite:1.0 alpha:0.16].CGColor;
    self.hudBadge.hidden = YES;
    [self.espCanvas addSubview:self.hudBadge];

    [self buildPillAndMenuInWindow:win];
    if (kRequireLicenseKey) {
        [self buildAuthOverlayInWindow:win];
    }

    self.displayLink = [CADisplayLink displayLinkWithTarget:self selector:@selector(renderFrame)];
    self.displayLink.preferredFramesPerSecond = self.smooth60Fps ? 60 : 30;
    [self.displayLink addToRunLoop:NSRunLoop.mainRunLoop forMode:NSRunLoopCommonModes];
}

- (UIView *)makeBentoCard:(CGRect)frame inParent:(UIView *)parent {
    UIView *box = [[UIView alloc] initWithFrame:frame];
    box.backgroundColor = [UIColor colorWithWhite:1.0 alpha:0.05];
    box.layer.cornerRadius = 11;
    box.layer.borderWidth = 0.7;
    box.layer.borderColor = [UIColor colorWithWhite:1.0 alpha:0.08].CGColor;
    [parent addSubview:box];
    return box;
}

- (void)buildPillAndMenuInWindow:(UIWindow *)win {
    // Sleek draggable pill
    self.pillContainer = CreateSecureContainer(CGRectMake(18, 56, 78, 30), YES);
    self.pillButton = [UIButton buttonWithType:UIButtonTypeCustom];
    self.pillButton.frame = self.pillContainer.bounds;
    self.pillButton.backgroundColor = [UIColor colorWithWhite:0.06 alpha:0.88];
    self.pillButton.layer.cornerRadius = 15;
    self.pillButton.layer.borderWidth = 1.1;
    [self.pillButton setTitle:@"● MIZ0" forState:UIControlStateNormal];
    [self.pillButton setTitleColor:UIColor.whiteColor forState:UIControlStateNormal];
    self.pillButton.titleLabel.font = [UIFont systemFontOfSize:11.5 weight:UIFontWeightBold];
    [self.pillButton addTarget:self action:@selector(toggleMenu) forControlEvents:UIControlEventTouchUpInside];

    UIPanGestureRecognizer *pan = [[UIPanGestureRecognizer alloc] initWithTarget:self action:@selector(dragPill:)];
    [self.pillButton addGestureRecognizer:pan];
    [self.pillContainer addSubview:self.pillButton];
    [win addSubview:self.pillContainer];

    // Premium Frosted Panel (268x336 fits all landscape iPhones cleanly)
    CGRect panelFrame = CGRectMake(18, 92, 268, 336);
    self.menuContainer = CreateSecureContainer(panelFrame, YES);
    self.menuContainer.hidden = YES;

    UIBlurEffect *blur = [UIBlurEffect effectWithStyle:UIBlurEffectStyleSystemUltraThinMaterialDark];
    self.menuCard = [[UIVisualEffectView alloc] initWithEffect:blur];
    self.menuCard.frame = self.menuContainer.bounds;
    self.menuCard.backgroundColor = [UIColor colorWithWhite:0.04 alpha:0.70];
    self.menuCard.layer.cornerRadius = 18;
    self.menuCard.clipsToBounds = YES;
    self.menuCard.layer.borderWidth = 1.0;
    [self.menuContainer addSubview:self.menuCard];

    UIView *cv = self.menuCard.contentView;

    // Header
    UILabel *title = [[UILabel alloc] initWithFrame:CGRectMake(14, 11, 145, 18)];
    title.text = @"MIZ0 FF PRO";
    title.textColor = UIColor.whiteColor;
    title.font = [UIFont systemFontOfSize:13.5 weight:UIFontWeightHeavy];
    [cv addSubview:title];

    UILabel *sub = [[UILabel alloc] initWithFrame:CGRectMake(14, 28, 120, 11)];
    sub.text = [NSString stringWithFormat:@"%@ • HEADSHOT", kModVersion];
    sub.textColor = [UIColor colorWithWhite:0.55 alpha:1.0];
    sub.font = [UIFont systemFontOfSize:8.5 weight:UIFontWeightSemibold];
    [cv addSubview:sub];

    self.modeBadge = [[UILabel alloc] initWithFrame:CGRectMake(174, 14, 80, 19)];
    self.modeBadge.font = [UIFont systemFontOfSize:8.8 weight:UIFontWeightBold];
    self.modeBadge.textAlignment = NSTextAlignmentCenter;
    self.modeBadge.layer.cornerRadius = 6;
    self.modeBadge.clipsToBounds = YES;
    [cv addSubview:self.modeBadge];

    // 3-Tab Segmented Control
    UISegmentedControl *tabs = [[UISegmentedControl alloc] initWithItems:@[@"ESP", @"HEAD", @"SYS"]];
    tabs.frame = CGRectMake(14, 46, 240, 26);
    tabs.selectedSegmentIndex = 0;
    tabs.backgroundColor = [UIColor colorWithWhite:1.0 alpha:0.07];
    tabs.selectedSegmentTintColor = [self accentBlue];
    [tabs setTitleTextAttributes:@{NSForegroundColorAttributeName: [UIColor colorWithWhite:0.78 alpha:1.0],
                                   NSFontAttributeName: [UIFont systemFontOfSize:11 weight:UIFontWeightSemibold]}
                        forState:UIControlStateNormal];
    [tabs setTitleTextAttributes:@{NSForegroundColorAttributeName: UIColor.blackColor,
                                   NSFontAttributeName: [UIFont systemFontOfSize:11 weight:UIFontWeightBold]}
                        forState:UIControlStateSelected];
    [tabs addTarget:self action:@selector(tabChanged:) forControlEvents:UIControlEventValueChanged];
    [cv addSubview:tabs];

    // --- TAB 1: ESP ---
    self.espTabView = [[UIView alloc] initWithFrame:CGRectMake(0, 78, 268, 252)];
    UIView *espCard = [self makeBentoCard:CGRectMake(12, 2, 244, 160) inParent:self.espTabView];
    [self addRow:@"Master ESP"   y:6   tag:1 initial:self.espEnabled   accent:[self accentBlue] inView:espCard];
    [self addRow:@"Corner Boxes" y:36  tag:2 initial:self.cornerBoxes  accent:[self accentBlue] inView:espCard];
    [self addRow:@"Snaplines"    y:66  tag:3 initial:self.snaplines    accent:[self accentBlue] inView:espCard];
    [self addRow:@"Health Bars"  y:96  tag:4 initial:self.healthBars   accent:[self accentBlue] inView:espCard];
    [self addRow:@"Distance (m)" y:126 tag:5 initial:self.showDistance accent:[self accentBlue] inView:espCard];

    UIView *espSliderCard = [self makeBentoCard:CGRectMake(12, 170, 244, 58) inParent:self.espTabView];
    self.distValueLabel = [self addSlider:@"Render Distance"
                                valueText:[NSString stringWithFormat:@"%.0fm", self.maxDistanceMeters]
                                        y:8 min:50.0f max:350.0f val:self.maxDistanceMeters
                                      tag:101 accent:[self accentBlue] inView:espSliderCard];
    [cv addSubview:self.espTabView];

    // --- TAB 2: HEADSHOT ONLY ---
    self.headTabView = [[UIView alloc] initWithFrame:CGRectMake(0, 78, 268, 252)];
    self.headTabView.hidden = YES;

    UIView *headCard = [self makeBentoCard:CGRectMake(12, 2, 244, 128) inParent:self.headTabView];
    [self addRow:@"Headshot Lock"   y:6  tag:9  initial:self.headAimEnabled    accent:[self accentCrimson] inView:headCard];
    [self addRow:@"Fire / Scope Only" y:36 tag:10 initial:self.aimOnlyWhenFiring accent:[self accentCrimson] inView:headCard];
    [self addRow:@"Ignore Knocked"  y:66 tag:11 initial:self.aimIgnoreKnocked  accent:[self accentCrimson] inView:headCard];
    [self addRow:@"Show FOV Ring"   y:96 tag:12 initial:self.showFovRing       accent:[self accentCrimson] inView:headCard];

    UIView *tuneCard = [self makeBentoCard:CGRectMake(12, 136, 244, 110) inParent:self.headTabView];
    self.fovValueLabel = [self addSlider:@"Head FOV"
                               valueText:[NSString stringWithFormat:@"%.0fpx", self.aimFovRadius]
                                       y:4 min:20.0f max:160.0f val:self.aimFovRadius
                                     tag:102 accent:[self accentCrimson] inView:tuneCard];
    self.smoothValueLabel = [self addSlider:@"Smoothness"
                                  valueText:[NSString stringWithFormat:@"%.0fx", self.aimSmoothness]
                                          y:38 min:1.0f max:18.0f val:self.aimSmoothness
                                        tag:103 accent:[self accentCrimson] inView:tuneCard];
    self.headTuneLabel = [self addSlider:@"Head Y-Tune"
                               valueText:[NSString stringWithFormat:@"%+.2fm", self.headYTune]
                                       y:72 min:-0.15f max:0.15f val:self.headYTune
                                     tag:104 accent:[self accentCrimson] inView:tuneCard];
    [cv addSubview:self.headTabView];

    // --- TAB 3: SYSTEM & LICENSE ---
    self.sysTabView = [[UIView alloc] initWithFrame:CGRectMake(0, 78, 268, 252)];
    self.sysTabView.hidden = YES;

    UIView *sysCard = [self makeBentoCard:CGRectMake(12, 2, 244, 128) inParent:self.sysTabView];
    [self addRow:@"Stream-Hide"  y:6  tag:6  initial:self.streamHide    accent:[self accentBlue] inView:sysCard];
    [self addRow:@"60 FPS Mode"  y:36 tag:7  initial:self.smooth60Fps   accent:[self accentBlue] inView:sysCard];
    [self addRow:@"Ignore Bots"  y:66 tag:13 initial:self.aimIgnoreBots accent:[self accentBlue] inView:sysCard];
    [self addRow:@"Demo Preview" y:96 tag:8  initial:self.demoPreview   accent:[self accentBlue] inView:sysCard];

    UIView *licCard = [self makeBentoCard:CGRectMake(12, 138, 244, 102) inParent:self.sysTabView];
    self.licenseInfoLabel = [[UILabel alloc] initWithFrame:CGRectMake(10, 8, 224, 32)];
    self.licenseInfoLabel.numberOfLines = 2;
    self.licenseInfoLabel.text = [NSString stringWithFormat:@"Status: %@\nHWID: %@",
                                  self.licenseExpiry, [self.deviceHWID substringToIndex:MIN(13, self.deviceHWID.length)]];
    self.licenseInfoLabel.textColor = [UIColor colorWithWhite:0.78 alpha:1.0];
    self.licenseInfoLabel.font = [UIFont monospacedSystemFontOfSize:10.0 weight:UIFontWeightMedium];
    [licCard addSubview:self.licenseInfoLabel];

    UIButton *copyBtn = [UIButton buttonWithType:UIButtonTypeSystem];
    copyBtn.frame = CGRectMake(10, 50, 108, 34);
    copyBtn.backgroundColor = [UIColor colorWithWhite:1.0 alpha:0.10];
    copyBtn.layer.cornerRadius = 8;
    [copyBtn setTitle:@"Copy HWID" forState:UIControlStateNormal];
    [copyBtn setTitleColor:UIColor.whiteColor forState:UIControlStateNormal];
    copyBtn.titleLabel.font = [UIFont systemFontOfSize:11 weight:UIFontWeightSemibold];
    [copyBtn addTarget:self action:@selector(copyHWID) forControlEvents:UIControlEventTouchUpInside];
    [licCard addSubview:copyBtn];

    UIButton *resetBtn = [UIButton buttonWithType:UIButtonTypeSystem];
    resetBtn.frame = CGRectMake(126, 50, 108, 34);
    resetBtn.backgroundColor = [UIColor colorWithRed:0.96 green:0.25 blue:0.37 alpha:0.20];
    resetBtn.layer.cornerRadius = 8;
    [resetBtn setTitle:@"Reset Config" forState:UIControlStateNormal];
    [resetBtn setTitleColor:[self accentCrimson] forState:UIControlStateNormal];
    resetBtn.titleLabel.font = [UIFont systemFontOfSize:11 weight:UIFontWeightSemibold];
    [resetBtn addTarget:self action:@selector(resetConfig) forControlEvents:UIControlEventTouchUpInside];
    [licCard addSubview:resetBtn];

    [cv addSubview:self.sysTabView];
    [win addSubview:self.menuContainer];
    [self refreshTheme];
}

- (void)buildAuthOverlayInWindow:(UIWindow *)win {
    CGSize b = win.bounds.size;
    CGRect f = CGRectMake((b.width - 280) * 0.5f, (b.height - 200) * 0.5f, 280, 200);
    self.authContainer = CreateSecureContainer(f, YES);

    UIBlurEffect *blur = [UIBlurEffect effectWithStyle:UIBlurEffectStyleSystemUltraThinMaterialDark];
    UIVisualEffectView *card = [[UIVisualEffectView alloc] initWithEffect:blur];
    card.frame = self.authContainer.bounds;
    card.backgroundColor = [UIColor colorWithWhite:0.05 alpha:0.82];
    card.layer.cornerRadius = 18;
    card.clipsToBounds = YES;
    card.layer.borderWidth = 1.0;
    card.layer.borderColor = [self accentBlue].CGColor;
    [self.authContainer addSubview:card];

    UIView *cv = card.contentView;
    UILabel *t = [[UILabel alloc] initWithFrame:CGRectMake(16, 16, 248, 22)];
    t.text = @"MIZ0 FF PRO — LICENSE";
    t.textColor = UIColor.whiteColor;
    t.font = [UIFont systemFontOfSize:14 weight:UIFontWeightHeavy];
    t.textAlignment = NSTextAlignmentCenter;
    [cv addSubview:t];

    self.keyField = [[UITextField alloc] initWithFrame:CGRectMake(16, 52, 248, 36)];
    self.keyField.placeholder = @"Enter MIZ0-XXXX-XXXX key";
    self.keyField.textColor = UIColor.whiteColor;
    self.keyField.backgroundColor = [UIColor colorWithWhite:1.0 alpha:0.08];
    self.keyField.layer.cornerRadius = 9;
    self.keyField.font = [UIFont monospacedSystemFontOfSize:12 weight:UIFontWeightMedium];
    self.keyField.textAlignment = NSTextAlignmentCenter;
    self.keyField.autocorrectionType = UITextAutocorrectionTypeNo;
    self.keyField.autocapitalizationType = UITextAutocapitalizationTypeAllCharacters;
    [cv addSubview:self.keyField];

    self.authStatusLabel = [[UILabel alloc] initWithFrame:CGRectMake(16, 94, 248, 20)];
    self.authStatusLabel.text = @"Bind to device HWID to unlock";
    self.authStatusLabel.textColor = [UIColor colorWithWhite:0.65 alpha:1.0];
    self.authStatusLabel.font = [UIFont systemFontOfSize:10.5 weight:UIFontWeightMedium];
    self.authStatusLabel.textAlignment = NSTextAlignmentCenter;
    [cv addSubview:self.authStatusLabel];

    UIButton *actBtn = [UIButton buttonWithType:UIButtonTypeSystem];
    actBtn.frame = CGRectMake(16, 126, 248, 38);
    actBtn.backgroundColor = [self accentBlue];
    actBtn.layer.cornerRadius = 10;
    [actBtn setTitle:@"ACTIVATE KEY" forState:UIControlStateNormal];
    [actBtn setTitleColor:UIColor.blackColor forState:UIControlStateNormal];
    actBtn.titleLabel.font = [UIFont systemFontOfSize:12.5 weight:UIFontWeightBold];
    [actBtn addTarget:self action:@selector(verifyLicenseKey) forControlEvents:UIControlEventTouchUpInside];
    [cv addSubview:actBtn];

    [win addSubview:self.authContainer];
}

- (void)verifyLicenseKey {
    NSString *key = [self.keyField.text stringByTrimmingCharactersInSet:[NSCharacterSet whitespaceAndNewlineCharacterSet]];
    if (key.length < 4) {
        self.authStatusLabel.text = @"Please enter a valid license key";
        self.authStatusLabel.textColor = [self accentCrimson];
        return;
    }
    self.authStatusLabel.text = @"Verifying with Miz0 server...";
    self.authStatusLabel.textColor = [self accentBlue];

    NSURL *url = [NSURL URLWithString:kAuthEndpointURL];
    NSMutableURLRequest *req = [NSMutableURLRequest requestWithURL:url];
    req.HTTPMethod = @"POST";
    [req setValue:@"application/json" forHTTPHeaderField:@"Content-Type"];
    NSDictionary *body = @{@"key": key, @"hwid": self.deviceHWID, @"game": @"ff"};
    req.HTTPBody = [NSJSONSerialization dataWithJSONObject:body options:0 error:nil];

    [[NSURLSession.sharedSession dataTaskWithRequest:req completionHandler:^(NSData *data, NSURLResponse *resp, NSError *err) {
        dispatch_async(dispatch_get_main_queue(), ^{
            if (err || !data) {
                self.authStatusLabel.text = @"Server unreachable — check internet";
                self.authStatusLabel.textColor = [self accentCrimson];
                return;
            }
            NSDictionary *json = [NSJSONSerialization JSONObjectWithData:data options:0 error:nil];
            if ([json[@"valid"] boolValue]) {
                self.isUnlocked = YES;
                self.licenseExpiry = json[@"expires"] ?: @"ACTIVE";
                self.licenseInfoLabel.text = [NSString stringWithFormat:@"Expires: %@\nHWID: %@",
                                              self.licenseExpiry, [self.deviceHWID substringToIndex:MIN(13, self.deviceHWID.length)]];
                self.authContainer.hidden = YES;
                [self.keyField resignFirstResponder];
                [self hapticTick];
            } else {
                self.authStatusLabel.text = json[@"message"] ?: @"Invalid or expired key";
                self.authStatusLabel.textColor = [self accentCrimson];
            }
        });
    }] resume];
}

- (void)refreshTheme {
    if (self.headAimEnabled) {
        self.modeBadge.text = @"HEADSHOT";
        self.modeBadge.textColor = [self accentCrimson];
        self.modeBadge.backgroundColor = [UIColor colorWithRed:0.96 green:0.25 blue:0.37 alpha:0.18];
        self.pillButton.layer.borderColor = [self accentCrimson].CGColor;
        self.menuCard.layer.borderColor = [UIColor colorWithRed:0.96 green:0.25 blue:0.37 alpha:0.35].CGColor;
    } else {
        self.modeBadge.text = @"READ-ONLY";
        self.modeBadge.textColor = [self accentBlue];
        self.modeBadge.backgroundColor = [UIColor colorWithRed:0.22 green:0.74 blue:0.97 alpha:0.16];
        self.pillButton.layer.borderColor = [self accentBlue].CGColor;
        self.menuCard.layer.borderColor = [UIColor colorWithWhite:1.0 alpha:0.15].CGColor;
    }
}

- (void)addRow:(NSString *)title y:(CGFloat)y tag:(NSInteger)tag initial:(BOOL)val accent:(UIColor *)accent inView:(UIView *)parent {
    UILabel *lbl = [[UILabel alloc] initWithFrame:CGRectMake(12, y + 4, 164, 18)];
    lbl.text = title;
    lbl.textColor = [UIColor colorWithWhite:0.94 alpha:1.0];
    lbl.font = [UIFont systemFontOfSize:11.8 weight:UIFontWeightMedium];
    [parent addSubview:lbl];

    UISwitch *sw = [[UISwitch alloc] initWithFrame:CGRectMake(184, y - 3, 0, 0)];
    sw.transform = CGAffineTransformMakeScale(0.70, 0.70);
    sw.onTintColor = accent;
    sw.on = val;
    sw.tag = tag;
    [sw addTarget:self action:@selector(switchChanged:) forControlEvents:UIControlEventValueChanged];
    [parent addSubview:sw];
}

- (UILabel *)addSlider:(NSString *)title valueText:(NSString *)valText
                     y:(CGFloat)y min:(float)minV max:(float)maxV val:(float)curV
                   tag:(NSInteger)tag accent:(UIColor *)accent inView:(UIView *)parent {
    UILabel *lbl = [[UILabel alloc] initWithFrame:CGRectMake(12, y, 130, 14)];
    lbl.text = title;
    lbl.textColor = [UIColor colorWithWhite:0.76 alpha:1.0];
    lbl.font = [UIFont systemFontOfSize:10.5 weight:UIFontWeightMedium];
    [parent addSubview:lbl];

    UILabel *valLbl = [[UILabel alloc] initWithFrame:CGRectMake(170, y, 62, 14)];
    valLbl.text = valText;
    valLbl.textColor = UIColor.whiteColor;
    valLbl.font = [UIFont monospacedDigitSystemFontOfSize:10.5 weight:UIFontWeightSemibold];
    valLbl.textAlignment = NSTextAlignmentRight;
    [parent addSubview:valLbl];

    UISlider *slider = [[UISlider alloc] initWithFrame:CGRectMake(12, y + 12, 220, 20)];
    slider.minimumValue = minV;
    slider.maximumValue = maxV;
    slider.value = curV;
    slider.tag = tag;
    slider.minimumTrackTintColor = accent;
    [slider addTarget:self action:@selector(sliderChanged:) forControlEvents:UIControlEventValueChanged];
    [parent addSubview:slider];
    return valLbl;
}

- (void)tabChanged:(UISegmentedControl *)seg {
    [self hapticTick];
    self.espTabView.hidden  = (seg.selectedSegmentIndex != 0);
    self.headTabView.hidden = (seg.selectedSegmentIndex != 1);
    self.sysTabView.hidden  = (seg.selectedSegmentIndex != 2);
    seg.selectedSegmentTintColor = (seg.selectedSegmentIndex == 1) ? [self accentCrimson] : [self accentBlue];
}

- (void)toggleMenu {
    [self hapticTick];
    if (!self.isUnlocked) {
        self.authContainer.hidden = NO;
        return;
    }
    BOOL show = self.menuContainer.hidden;
    if (show && self.hostWindow) {
        CGRect b = self.hostWindow.bounds;
        CGFloat x = std::max((CGFloat)10.0, std::min(b.size.width  - 278.0, CGRectGetMinX(self.pillContainer.frame)));
        CGFloat y = std::max((CGFloat)10.0, std::min(b.size.height - 346.0, CGRectGetMaxY(self.pillContainer.frame) + 6.0));
        self.menuContainer.frame = CGRectMake(x, y, 268, 336);
        self.menuContainer.alpha = 0.0;
        self.menuContainer.transform = CGAffineTransformMakeScale(0.94, 0.94);
        self.menuContainer.hidden = NO;
        [UIView animateWithDuration:0.22 delay:0 usingSpringWithDamping:0.82 initialSpringVelocity:0.5 options:0 animations:^{
            self.menuContainer.alpha = 1.0;
            self.menuContainer.transform = CGAffineTransformIdentity;
        } completion:nil];
    } else {
        [UIView animateWithDuration:0.14 animations:^{
            self.menuContainer.alpha = 0.0;
            self.menuContainer.transform = CGAffineTransformMakeScale(0.95, 0.95);
        } completion:^(BOOL finished) {
            self.menuContainer.hidden = YES;
            self.menuContainer.transform = CGAffineTransformIdentity;
        }];
    }
}

- (void)dragPill:(UIPanGestureRecognizer *)pan {
    if (!self.hostWindow) return;
    CGPoint t = [pan translationInView:self.hostWindow];
    CGRect b = self.hostWindow.bounds;
    CGFloat nx = std::max((CGFloat)44.0, std::min(b.size.width  - 44.0, self.pillContainer.center.x + t.x));
    CGFloat ny = std::max((CGFloat)36.0, std::min(b.size.height - 30.0, self.pillContainer.center.y + t.y));
    self.pillContainer.center = CGPointMake(nx, ny);
    [pan setTranslation:CGPointZero inView:self.hostWindow];
}

- (void)copyHWID {
    [self hapticTick];
    UIPasteboard.generalPasteboard.string = self.deviceHWID;
    self.licenseInfoLabel.text = @"HWID copied to clipboard!";
}

- (void)resetConfig {
    [self hapticTick];
    [[NSUserDefaults standardUserDefaults] removeObjectForKey:@"miz0_ff_saved_v2"];
    [self loadSavedConfig];
    [self refreshTheme];
}

- (void)sliderChanged:(UISlider *)slider {
    if (slider.tag == 101) {
        self.maxDistanceMeters = roundf(slider.value / 10.0f) * 10.0f;
        self.distValueLabel.text = [NSString stringWithFormat:@"%.0fm", self.maxDistanceMeters];
    } else if (slider.tag == 102) {
        self.aimFovRadius = roundf(slider.value / 5.0f) * 5.0f;
        self.fovValueLabel.text = [NSString stringWithFormat:@"%.0fpx", self.aimFovRadius];
    } else if (slider.tag == 103) {
        self.aimSmoothness = roundf(slider.value);
        self.smoothValueLabel.text = [NSString stringWithFormat:@"%.0fx", self.aimSmoothness];
    } else if (slider.tag == 104) {
        self.headYTune = roundf(slider.value * 100.0f) / 100.0f;
        self.headTuneLabel.text = [NSString stringWithFormat:@"%+.2fm", self.headYTune];
    }
    [self saveConfig];
}

- (void)switchChanged:(UISwitch *)sw {
    [self hapticTick];
    switch (sw.tag) {
        case 1: self.espEnabled   = sw.isOn; break;
        case 2: self.cornerBoxes  = sw.isOn; break;
        case 3: self.snaplines    = sw.isOn; break;
        case 4: self.healthBars   = sw.isOn; break;
        case 5: self.showDistance = sw.isOn; break;
        case 6: {
            self.streamHide = sw.isOn;
            UIView *targetHost = self.streamHide ? self.espSecureHost : self.espNormalHost;
            if (self.espCanvas.superview != targetHost) {
                [self.espCanvas removeFromSuperview];
                [targetHost addSubview:self.espCanvas];
            }
            break;
        }
        case 7:
            self.smooth60Fps = sw.isOn;
            self.displayLink.preferredFramesPerSecond = sw.isOn ? 60 : 30;
            break;
        case 8:  self.demoPreview       = sw.isOn; break;
        case 9:
            self.headAimEnabled = sw.isOn;
            [self refreshTheme];
            break;
        case 10: self.aimOnlyWhenFiring = sw.isOn; break;
        case 11: self.aimIgnoreKnocked  = sw.isOn; break;
        case 12: self.showFovRing       = sw.isOn; break;
        case 13: self.aimIgnoreBots     = sw.isOn; break;
        default: break;
    }
    [self saveConfig];
}

- (void)drawTarget:(CGRect)rect
           hpRatio:(float)hp
         distMeter:(float)distM
             isBot:(BOOL)isBot
          labelIdx:(NSInteger *)labelIdx
            pBoxes:(UIBezierPath *)pBoxes
            bBoxes:(UIBezierPath *)bBoxes
             heads:(UIBezierPath *)heads
             lines:(UIBezierPath *)lines
              hpBg:(UIBezierPath *)hpBg
            hpHigh:(UIBezierPath *)hpHigh
             hpMid:(UIBezierPath *)hpMid
             hpLow:(UIBezierPath *)hpLow
            screen:(CGSize)sz {
    UIBezierPath *targetBox = isBot ? bBoxes : pBoxes;
    if (self.cornerBoxes) {
        AppendCornerBox(targetBox, rect);
    } else {
        [targetBox appendPath:[UIBezierPath bezierPathWithRect:rect]];
    }

    CGFloat hr = std::max((CGFloat)2.2, std::min((CGFloat)5.5, rect.size.height * 0.048f));
    CGRect headRect = CGRectMake(CGRectGetMidX(rect) - hr, CGRectGetMinY(rect) + hr * 1.4f, hr * 2.0f, hr * 2.0f);
    [heads appendPath:[UIBezierPath bezierPathWithOvalInRect:headRect]];

    if (self.snaplines) {
        [lines moveToPoint:CGPointMake(sz.width * 0.5f, 50.0f)];
        [lines addLineToPoint:CGPointMake(CGRectGetMidX(rect), CGRectGetMinY(rect))];
    }

    if (self.healthBars) {
        float c = std::max(0.0f, std::min(1.0f, hp));
        CGFloat x = CGRectGetMinX(rect) - 5.5f;
        CGFloat bottom = CGRectGetMaxY(rect);
        CGFloat topFull = CGRectGetMinY(rect);
        CGFloat topFill = bottom - (rect.size.height * c);

        [hpBg moveToPoint:CGPointMake(x, bottom)];
        [hpBg addLineToPoint:CGPointMake(x, topFull)];

        UIBezierPath *hpPath = (c >= 0.60f) ? hpHigh : ((c >= 0.30f) ? hpMid : hpLow);
        [hpPath moveToPoint:CGPointMake(x, bottom)];
        [hpPath addLineToPoint:CGPointMake(x, topFill)];
    }

    if (self.showDistance && *labelIdx < kMaxLabels) {
        CATextLayer *tl = self.distLabels[*labelIdx];
        tl.string = [NSString stringWithFormat:isBot ? @"BOT • %.0fm" : @"%.0fm", distM];
        tl.frame = CGRectMake(CGRectGetMidX(rect) - 36.0f, CGRectGetMaxY(rect) + 2.0f, 72.0f, 14.0f);
        tl.hidden = NO;
        (*labelIdx)++;
    }
}

- (void)renderFrame {
    if (!self.isUnlocked) return;

    CGSize sz = self.espCanvas.bounds.size;
    CGPoint screenCenter = CGPointMake(sz.width * 0.5f, sz.height * 0.5f);

    UIBezierPath *pBoxes = [UIBezierPath bezierPath];
    UIBezierPath *bBoxes = [UIBezierPath bezierPath];
    UIBezierPath *heads  = [UIBezierPath bezierPath];
    UIBezierPath *lines  = [UIBezierPath bezierPath];
    UIBezierPath *fovP   = [UIBezierPath bezierPath];
    UIBezierPath *hpBg   = [UIBezierPath bezierPath];
    UIBezierPath *hpHigh = [UIBezierPath bezierPath];
    UIBezierPath *hpMid  = [UIBezierPath bezierPath];
    UIBezierPath *hpLow  = [UIBezierPath bezierPath];

    NSInteger usedLabels = 0;
    NSInteger enemyCount = 0;

    if (self.headAimEnabled && self.showFovRing) {
        CGFloat r = self.aimFovRadius;
        CGRect circle = CGRectMake(screenCenter.x - r, screenCenter.y - r, r * 2.0f, r * 2.0f);
        [fovP appendPath:[UIBezierPath bezierPathWithOvalInRect:circle]];
    }

    if (self.demoPreview) {
        if (self.espEnabled) {
            CGRect r1 = CGRectMake(sz.width * 0.63f - 26, sz.height * 0.52f - 54, 52, 108);
            CGRect r2 = CGRectMake(sz.width * 0.80f - 20, sz.height * 0.44f - 36, 40, 72);
            [self drawTarget:r1 hpRatio:0.86f distMeter:34.0f isBot:NO  labelIdx:&usedLabels
                      pBoxes:pBoxes bBoxes:bBoxes heads:heads lines:lines
                        hpBg:hpBg hpHigh:hpHigh hpMid:hpMid hpLow:hpLow screen:sz];
            [self drawTarget:r2 hpRatio:0.35f distMeter:98.0f isBot:YES labelIdx:&usedLabels
                      pBoxes:pBoxes bBoxes:bBoxes heads:heads lines:lines
                        hpBg:hpBg hpHigh:hpHigh hpMid:hpMid hpLow:hpLow screen:sz];
            enemyCount = 2;
        }
    } else if ((self.espEnabled || self.headAimEnabled) && Miz0FFOffsets::MatchStaticPtr != 0x0) {
        uintptr_t match = 0, localPlayer = 0, listPtr = 0, itemsPtr = 0, camPtr = 0;
        int32_t playerCount = 0;
        Mat4 viewMat{};
        Vec3 camPos{};

        if (SafeRead(self.unityBase + Miz0FFOffsets::MatchStaticPtr, match) &&
            SafeRead(match + Miz0FFOffsets::LocalPlayer, localPlayer) &&
            SafeRead(match + Miz0FFOffsets::PlayerList, listPtr) &&
            SafeRead(listPtr + Miz0FFOffsets::ListItems, itemsPtr) &&
            SafeRead(listPtr + Miz0FFOffsets::ListCount, playerCount) &&
            SafeRead(localPlayer + Miz0FFOffsets::MainCamera, camPtr) &&
            SafeRead(camPtr + Miz0FFOffsets::ViewMatrix, viewMat)) {

            SafeRead(camPtr + Miz0FFOffsets::CameraPos, camPos);
            int32_t myTeam = -1;
            SafeRead(localPlayer + Miz0FFOffsets::TeamID, myTeam);

            bool hasBestTarget = false;
            float bestFovDist = self.aimFovRadius;
            Vec3 bestHeadWorld{};

            int32_t limit = std::min(playerCount, 64);
            for (int32_t i = 0; i < limit; i++) {
                uintptr_t player = 0;
                if (!SafeRead(itemsPtr + Miz0FFOffsets::ArrayFirstElem + (uintptr_t)i * sizeof(uintptr_t), player) ||
                    !player || player == localPlayer)
                    continue;

                bool dead = false, knocked = false;
                int32_t team = -2;
                SafeRead(player + Miz0FFOffsets::IsDead, dead);
                SafeRead(player + Miz0FFOffsets::TeamID, team);
                if (Miz0FFOffsets::IsKnocked != 0x0) {
                    SafeRead(player + Miz0FFOffsets::IsKnocked, knocked);
                }

                float hp = 0.0f, maxHp = 200.0f;
                if (Miz0FFOffsets::kHealthIsInt) {
                    int32_t hpI = 0, maxHpI = 200;
                    SafeRead(player + Miz0FFOffsets::CurHP, hpI);
                    SafeRead(player + Miz0FFOffsets::MaxHP, maxHpI);
                    hp = (float)hpI; maxHp = (float)maxHpI;
                } else {
                    SafeRead(player + Miz0FFOffsets::CurHP, hp);
                    SafeRead(player + Miz0FFOffsets::MaxHP, maxHp);
                }

                if (dead || hp <= 0.0f || maxHp <= 0.0f || maxHp > 500.0f || (myTeam >= 0 && team == myTeam))
                    continue;

                Vec3 rootPos{};
                if (!SafeRead(player + Miz0FFOffsets::RootPos, rootPos)) continue;

                Vec3 headPos = { rootPos.x, rootPos.y + kHeadHeightOffset, rootPos.z };
                if (Miz0FFOffsets::HeadPos != 0x0) {
                    SafeRead(player + Miz0FFOffsets::HeadPos, headPos);
                }
                headPos.y += self.headYTune;

                float dx = rootPos.x - camPos.x, dy = rootPos.y - camPos.y, dz = rootPos.z - camPos.z;
                float distMeters = sqrtf(dx * dx + dy * dy + dz * dz);
                if (distMeters < 1.0f || distMeters > self.maxDistanceMeters) continue;

                enemyCount++;

                bool isBot = false;
                if (Miz0FFOffsets::IsBot != 0x0) {
                    SafeRead(player + Miz0FFOffsets::IsBot, isBot);
                }

                if (self.espEnabled) {
                    Vec3 topWorld = { rootPos.x, rootPos.y + kFallbackHeight, rootPos.z };
                    CGPoint topPt{}, botPt{};
                    if (WorldToScreen(topWorld, viewMat, sz, topPt) &&
                        WorldToScreen(rootPos, viewMat, sz, botPt)) {
                        CGFloat h = fabs(botPt.y - topPt.y);
                        if (h >= 6.0f && h <= sz.height) {
                            CGFloat w = h * 0.50f;
                            CGRect rect = CGRectMake(topPt.x - w * 0.5f, topPt.y, w, h);
                            [self drawTarget:rect hpRatio:(hp / maxHp) distMeter:distMeters isBot:isBot
                                    labelIdx:&usedLabels pBoxes:pBoxes bBoxes:bBoxes heads:heads
                                       lines:lines hpBg:hpBg hpHigh:hpHigh hpMid:hpMid hpLow:hpLow screen:sz];
                        }
                    }
                }

                // STRICTLY HEADSHOT-ONLY TARGETING
                if (self.headAimEnabled &&
                    !(self.aimIgnoreBots && isBot) &&
                    !(self.aimIgnoreKnocked && knocked)) {
                    CGPoint headPt{};
                    if (WorldToScreen(headPos, viewMat, sz, headPt)) {
                        float sx = (float)(headPt.x - screenCenter.x);
                        float sy = (float)(headPt.y - screenCenter.y);
                        float screenDist = sqrtf(sx * sx + sy * sy);
                        if (screenDist < bestFovDist) {
                            bestFovDist = screenDist;
                            bestHeadWorld = headPos;
                            hasBestTarget = true;
                        }
                    }
                }
            }

            if (self.headAimEnabled && hasBestTarget && Miz0FFOffsets::AimRotation != 0x0) {
                bool shouldAim = YES;
                if (self.aimOnlyWhenFiring &&
                    (Miz0FFOffsets::IsFiring != 0x0 || Miz0FFOffsets::IsSighting != 0x0)) {
                    bool firing = false, sighting = false;
                    if (Miz0FFOffsets::IsFiring != 0x0)   SafeRead(localPlayer + Miz0FFOffsets::IsFiring, firing);
                    if (Miz0FFOffsets::IsSighting != 0x0) SafeRead(localPlayer + Miz0FFOffsets::IsSighting, sighting);
                    shouldAim = (firing || sighting);
                }

                if (shouldAim) {
                    Quat curRot{};
                    if (SafeRead(localPlayer + Miz0FFOffsets::AimRotation, curRot)) {
                        Vec3 dir = {
                            bestHeadWorld.x - camPos.x,
                            bestHeadWorld.y - camPos.y,
                            bestHeadWorld.z - camPos.z
                        };
                        Quat targetRot = QuatLookRotation(dir);
                        Quat nextRot   = QuatSmoothStep(curRot, targetRot, self.aimSmoothness);
                        SafeWrite(localPlayer + Miz0FFOffsets::AimRotation, nextRot);
                    }
                }
            }
        }
    }

    [CATransaction begin];
    [CATransaction setDisableActions:YES];
    self.playerBoxLayer.path = pBoxes.CGPath;
    self.botBoxLayer.path    = bBoxes.CGPath;
    self.headLayer.path      = heads.CGPath;
    self.lineLayer.path      = lines.CGPath;
    self.fovLayer.path       = fovP.CGPath;
    self.hpBgLayer.path      = hpBg.CGPath;
    self.hpHighLayer.path    = hpHigh.CGPath;
    self.hpMidLayer.path     = hpMid.CGPath;
    self.hpLowLayer.path     = hpLow.CGPath;

    for (NSInteger i = usedLabels; i < kMaxLabels; i++) {
        self.distLabels[i].hidden = YES;
    }

    if (self.espEnabled && enemyCount > 0) {
        self.hudBadge.text = [NSString stringWithFormat:@"MIZ0 PRO  •  %ld NEAR", (long)enemyCount];
        self.hudBadge.hidden = NO;
    } else {
        self.hudBadge.hidden = YES;
    }
    [CATransaction commit];
}

@end

static Miz0FFProController *gMiz0FFPro = nil;

__attribute__((constructor))
static void Miz0FFProInit(void) {
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(4.0 * NSEC_PER_SEC)),
                   dispatch_get_main_queue(), ^{
        gMiz0FFPro = [[Miz0FFProController alloc] init];
        [gMiz0FFPro attach];
    });
}
