using Lumina.Data;
using Navex.Hosting;

namespace Navex.UI;

internal readonly struct Localization
(
    Language language
)
{
    public static readonly Language[] Languages =
    [
        Language.ChineseSimplified,
        Language.English,
        Language.Japanese,
        Language.German,
        Language.French,
        Language.TraditionalChinese,
        Language.Korean
    ];

    public static readonly string[] LanguageNames =
    [
        "简体中文",
        "English",
        "日本語",
        "Deutsch",
        "Français",
        "繁體中文",
        "한국어"
    ];

    public int LanguageIndex => language switch
    {
        Language.ChineseSimplified                                 => 0,
        Language.English                                           => 1,
        Language.Japanese                                          => 2,
        Language.German                                            => 3,
        Language.French                                            => 4,
        Language.ChineseTraditional or Language.TraditionalChinese => 5,
        Language.Korean                                            => 6,
        _                                                          => 0
    };

    public string NavGeneral => Select("常规", "General", "一般", "Allgemein", "Général", "一般", "일반");

    public string NavMovement => Select("移动", "Movement", "移動", "Bewegung", "Déplacement", "移動", "이동");

    public string NavDisplayAndDTR => Select("显示与状态栏", "Display & Bar", "表示と情報欄", "Anzeige & Leiste", "Affichage & Barre", "顯示與資訊欄", "표시 및 정보 바");

    public string NavHelp => Select("帮助", "Help", "ヘルプ", "Hilfe", "Aide", "說明", "도움말");

    public string DeveloperTools => Select("开发者工具", "Developer Tools", "開発者ツール", "Entwicklertools", "Outils développeur", "開發者工具", "개발자 도구");

    public string OpenDebugWindow => Select("调试台", "Debug Console", "デバッグ", "Konsole", "Console", "除錯台", "디버그");

    public string OpenEditorWindow => Select("区域编辑器", "Zone Editor", "エリア編集", "Editor", "Éditeur", "區域編輯器", "에디터");

    public string CardGeneral => Select("语言与加载", "Language & Loading", "言語と読み込み", "Sprache & Laden", "Langue et chargement", "語言與載入", "언어 및 로드");

    public string CardCache => Select("导航缓存", "Navigation Cache", "キャッシュ", "Navigationscache", "Cache de navigation", "導航快取", "탐색 캐시");

    public string CardMovementControl => Select("移动控制", "Movement Control", "移動制御", "Bewegungssteuerung", "Contrôle du déplacement", "移動控制", "이동 제어");

    public string CardStuckRecovery => Select("卡死脱困", "Stuck Recovery", "スタック復帰", "Befreiung bei Stillstand", "Déblocage", "卡住脫困", "끼임 해제");

    public string CardPathOverlay => Select("3D 路径显示", "3D Path Overlay", "3D 経路表示", "3D-Pfadanzeige", "Affichage 3D du chemin", "3D 路徑顯示", "3D 경로 표시");

    public string CardDTR => Select("“基本情报”界面条目", "Server Info Bar", "サーバー情報", "Serverinfo", "Infos serveur", "「基本情報」介面項目", "서버 정보");

    public string CardCommands => Select("常用命令", "Commands", "コマンド一覧", "Befehle", "Commandes", "常用命令", "명령어");

    public string LanguageLabel => Select("语言", "Language", "言語", "Sprache", "Langue", "語言", "언어");

    public string MoreLanguages => Select("其他语言", "More", "その他", "Weitere", "Autres", "其他語言", "기타 언어");

    public string AutoLoadStrategy => Select("自动加载策略", "Auto-Load", "自動読込", "Autom. Laden", "Chargement auto", "自動載入策略", "자동 로드");

    public string RetentionLimit => Select("保留上限", "Retention Limit", "保持上限", "Aufbewahrung", "Limite de rétention", "保留上限", "보관 상한");

    public string PermanentOption => Select("0 (永久)", "0 (Forever)", "0 (無制限)", "0 (Immer)", "0 (Illimité)", "0 (永久)", "0 (영구)");

    public string CacheActions => Select("缓存操作", "Cache Actions", "キャッシュ操作", "Cache-Aktionen", "Actions du cache", "快取操作", "캐시 작업");

    public string CancelStrategy => Select("取消策略", "Cancel Policy", "キャンセル動作", "Abbruchverhalten", "Annulation", "取消策略", "취소 동작");

    public string ArrivalDistance => Select("到达判定距离 (m)", "Arrival Distance (m)", "到着判定距離 (m)", "Ankunftsabstand (m)", "Distance d'arrivée (m)", "到達判定距離 (m)", "도착 판정 거리 (m)");

    public string StuckSwitch => Select("脱困开关", "Recovery", "復帰処理", "Befreiung", "Déblocage", "脫困開關", "끼임 해제");

    public string StuckThreshold => Select("触发阈值 (s)", "Trigger Threshold (s)", "判定しきい値 (s)", "Schwellenwert (s)", "Seuil de déclenchement (s)", "觸發閾值 (s)", "감지 임계값 (s)");

    public string PathDrawing => Select("路径绘制", "Path Overlay", "経路描画", "Pfadzeichnung", "Tracé du chemin", "路徑繪製", "경로 그리기");

    public string HiddenUILabel => Select("隐藏界面", "Hidden Game UI", "UI 非表示時", "UI ausgeblendet", "Interface masquée", "隱藏介面", "UI 숨김 시");

    public string EntryToggle => Select("条目开关", "Bar Entry", "項目表示", "Eintrag", "Entrée", "項目開關", "항목 표시");

    public string QuickClickActions => Select("快捷点击动作", "Click Actions", "クリック操作", "Klickaktionen", "Actions au clic", "快捷點擊動作", "클릭 동작");

    public string CommandPrefixHint => Select("支持 /nx 与 /navex 前缀", "Supports /nx and /navex prefixes", "/nx と /navex の両方に対応", "Unterstützt /nx und /navex", "Prend en charge /nx et /navex", "支援 /nx 與 /navex 前綴", "/nx 및 /navex 접두사 지원");

    public string AutoLoadNavmesh => Select
    (
        "切换区域时自动加载导航",
        "Load navigation data when changing zones",
        "エリア移動時にナビゲーションデータを自動読み込み",
        "Navigationsdaten beim Gebietswechsel laden",
        "Charger les données de navigation au changement de zone",
        "切換區域時自動載入導航",
        "지역 변경 시 탐색 데이터 자동 로드"
    );

    public string AutoLoadNavmeshHelp => Select
    (
        "切换区域时，自动构建导航数据或加载已有的缓存数据。",
        "Automatically build navigation data or load existing cached data when changing zones.",
        "エリア移動時に、ナビゲーションデータを自動で構築するか、既存のキャッシュを読み込みます。",
        "Beim Gebietswechsel automatisch Navigationsdaten erstellen oder vorhandene Cache-Daten laden.",
        "Générer automatiquement les données de navigation ou charger le cache existant au changement de zone.",
        "切換區域時，自動建置導航資料或載入已有的快取資料。",
        "지역 변경 시 탐색 데이터를 자동으로 생성하거나 기존 캐시 데이터를 로드합니다."
    );

    public string CacheRetentionDays => Select
    (
        "旧缓存保留时间（天）",
        "Old cache retention (days)",
        "古いキャッシュの保持日数",
        "Aufbewahrungsdauer alter Caches (Tage)",
        "Durée de conservation du cache (jours)",
        "舊快取保留時間（天）",
        "오래된 캐시 보관 기간 (일)"
    );

    public string CacheRetentionDaysHelp => Select
    (
        "任一新导航数据构建完成后，会检查并移除超过该时长未使用的导航缓存；设为0表示保留全部缓存。",
        "After any new navigation data is built, check for and remove navigation caches unused for longer than this period. Set to 0 to keep all caches.",
        "新しいナビゲーションデータの構築が完了するたびに、指定日数を超えて使用していないキャッシュを確認して削除します。0 にするとすべて保持します。",
        "Nach jeder Erstellung neuer Navigationsdaten prüfen, welche Navigationscaches länger als angegeben ungenutzt sind, und diese entfernen. 0 behält alle Caches.",
        "Après chaque génération de nouvelles données de navigation, rechercher et supprimer les caches inutilisés depuis plus longtemps que cette durée. 0 conserve tous les caches.",
        "任一新導航資料建置完成後，會檢查並移除超過該時長未使用的導航快取；設為 0 表示保留全部快取。",
        "새 탐색 데이터 생성이 완료될 때마다 지정한 기간보다 오래 사용하지 않은 탐색 캐시를 확인하고 삭제합니다. 0으로 설정하면 모두 보관합니다."
    );

    public string CacheSummary => Select("缓存占用", "Cache Usage", "キャッシュ使用量", "Cache-Nutzung", "Utilisation du cache", "快取佔用", "캐시 사용량");

    public string OpenCacheFolder => Select("打开缓存目录", "Open Cache Folder", "フォルダを開く", "Cache-Ordner öffnen", "Ouvrir le dossier", "開啟快取目錄", "캐시 폴더 열기");

    public string ClearExpiredCache => Select("清理过期", "Prune Expired", "期限切れ削除", "Abgelaufene löschen", "Purger expirés", "清理過期", "만료 정리");

    public string ReloadAction => Select("重载", "Reload", "再読込", "Neu laden", "Recharger", "重載", "다시 로드");

    public string RebuildAction => Select("重建", "Rebuild", "再構築", "Neu bauen", "Reconstruire", "重建", "재구축");

    public string StopAction => Select("停止", "Stop", "停止", "Stoppen", "Arrêter", "停止", "중지");

    public string PauseAction => Select("暂停", "Pause", "一時停止", "Pause", "Pause", "暫停", "일시정지");

    public string ResumeAction => Select("继续", "Resume", "再開", "Fortsetzen", "Reprendre", "繼續", "재개");

    public string CopyAction => Select("复制", "Copy", "コピー", "Kopieren", "Copier", "複製", "복사");

    public string ShowWaypoints => Select("显示路径", "Show path", "経路を表示", "Pfad anzeigen", "Afficher le chemin", "顯示路徑", "경로 표시");

    public string ShowWaypointsHelp => Select
    (
        "寻路过程中，在游戏画面中绘制当前导航路径。",
        "Draw the current navigation path in the game world while moving.",
        "移動中、現在のナビゲーション経路をゲーム画面に描画します。",
        "Während der Navigation den aktuellen Pfad in der Spielwelt zeichnen.",
        "Afficher le chemin de navigation actuel dans le monde pendant le déplacement.",
        "尋路過程中，在遊戲畫面中繪製目前導航路徑。",
        "경로 이동 중 게임 화면에 현재 탐색 경로를 표시합니다."
    );

    public string ColorWaypointsByAction => Select
    (
        "按动作类型着色",
        "Color segments by action type",
        "移動種別ごとに色分け",
        "Nach Aktionstyp einfärben",
        "Colorer selon le type d'action",
        "依動作類型著色",
        "동작 유형별 색상 구분"
    );

    public string ColorWaypointsByActionHelp => Select
    (
        "区分步行、飞行、跳跃、下落与起降路段颜色；关闭后统一使用品牌蓝绘制。",
        "Use distinct colors for walk, flight, jump, drop, and takeoff/landing segments; disable for a single uniform accent color.",
        "歩行・飛行・ジャンプ・落下・離着陸を色分けします。オフにすると単色で描画します。",
        "Unterscheidet Farben für Gehen, Fliegen, Springen, Fallen sowie Starten/Landen; deaktiviert wird eine einheitliche Akzentfarbe genutzt.",
        "Utiliser des couleurs distinctes pour la marche, le vol, le saut, la chute et le décollage/atterrissage.",
        "區分步行、飛行、跳躍、下落與起降路段顏色；關閉後統一使用品牌藍繪製。",
        "도보, 비행, 점프, 낙하, 이착륙 구간을 색상으로 구분합니다. 끄면 단일 강조색으로 표시합니다."
    );

    public string ShowWaypointNodes => Select
        ("显示航点标记", "Show waypoint markers", "経由点マーカーを表示", "Wegpunktmarkierungen anzeigen", "Afficher les repères", "顯示航點標記", "경유지 마커 표시");

    public string WaypointLineThickness => Select("路径线宽", "Path line width", "経路の線幅", "Pfadlinienbreite", "Épaisseur du tracé", "路徑線寬", "경로 선 굵기");

    public string RenderWhenGameUIHidden => Select
    (
        "隐藏游戏界面时仍然渲染",
        "Render while the game UI is hidden",
        "ゲーム UI 非表示時も描画",
        "Bei ausgeblendeter Spieloberfläche weiter rendern",
        "Afficher même si l’interface du jeu est masquée",
        "隱藏遊戲介面時仍然繪製",
        "게임 UI를 숨겨도 렌더링"
    );

    public string RenderWhenGameUIHiddenHelp => Select
    (
        "隐藏游戏界面时，仍然继续渲染插件绘制的界面元素。",
        "Keep rendering the plugin’s visual elements when the game UI is hidden.",
        "ゲーム UI を非表示にしても、プラグインの表示要素を描画し続けます。",
        "Die Anzeigeelemente des Plugins auch bei ausgeblendeter Spieloberfläche weiter zeichnen.",
        "Continuer à afficher les éléments visuels du plugin lorsque l’interface du jeu est masquée.",
        "隱藏遊戲介面時，仍然繼續繪製外掛的介面元素。",
        "게임 UI가 숨겨져 있어도 플러그인의 화면 요소를 계속 렌더링합니다."
    );

    public string EnableDTR => Select
    (
        "启用“基本情报”界面条目",
        "Enable Server Info Bar entry",
        "サーバー情報に項目を表示",
        "Serverinfo-Eintrag aktivieren",
        "Activer l’entrée Infos serveur",
        "啟用「基本情報」介面項目",
        "서버 정보 항목 활성화"
    );

    public string EnableDTRHelp => Select
    (
        "在“基本情报”界面内新增条目，用以显示当前导航状态，支持悬浮查看详情与快捷点击。",
        "Add an entry to the Server Info Bar to display navigation status, with hover details and quick click actions.",
        "サーバー情報に項目を追加し、現在のナビゲーション状態を表示します。ツールチップ表示やクリック操作にも対応しています。",
        "Fügt der Serverinfo einen Eintrag zur Anzeige des Navigationsstatus hinzu, mit Tooltip-Details und Schnellklick-Aktionen.",
        "Ajoute une entrée dans les infos serveur pour afficher l’état de navigation, avec infobulle et actions au clic.",
        "在「基本情報」介面內新增項目，用以顯示目前導航狀態，支援懸浮檢視詳情與快捷點擊。",
        "서버 정보 바에 항목을 추가하여 현재 탐색 상태를 표시하며, 툴팁 상세 보기와 클릭 동작을 지원합니다."
    );

    public string ShowDTRPrefix => Select
    (
        "显示名称前缀 (Navex)",
        "Show name prefix (Navex)",
        "プラグイン名を表示 (Navex)",
        "Namenspräfix anzeigen (Navex)",
        "Afficher le préfixe (Navex)",
        "顯示名稱前綴 (Navex)",
        "이름 접두사 표시 (Navex)"
    );

    public string DTRIdleLeftClick => Select
        ("空闲时左键点击", "Left-click when idle", "待機時の左クリック", "Linksklick im Leerlauf", "Clic gauche au repos", "空閒時左鍵點擊", "대기 시 왼쪽 클릭");

    public string DTRIdleRightClick => Select
        ("空闲时右键点击", "Right-click when idle", "待機時の右クリック", "Rechtsklick im Leerlauf", "Clic droit au repos", "空閒時右鍵點擊", "대기 시 오른쪽 클릭");

    public string DTRMovingLeftClick => Select
        ("移动时左键点击", "Left-click while moving", "移動時の左クリック", "Linksklick in Bewegung", "Clic gauche en déplacement", "移動時左鍵點擊", "이동 중 왼쪽 클릭");

    public string DTRMovingRightClick => Select
        ("移动时右键点击", "Right-click while moving", "移動時の右クリック", "Rechtsklick in Bewegung", "Clic droit en déplacement", "移動時右鍵點擊", "이동 중 오른쪽 클릭");

    public string CancelMoveOnUserInput => Select
    (
        "手动移动时取消寻路",
        "Cancel navigation when moving manually",
        "手動移動時にナビゲーションをキャンセル",
        "Navigation bei manueller Bewegung abbrechen",
        "Annuler la navigation lors d’un déplacement manuel",
        "手動移動時取消尋路",
        "직접 이동 시 경로 이동 취소"
    );

    public string CancelMoveOnUserInputHelp => Select
    (
        "手动移动角色时，立刻取消当前正在进行的寻路任务。",
        "Immediately cancel the current navigation task when moving the character manually.",
        "キャラクターを手動で移動すると、実行中のナビゲーションを直ちにキャンセルします。",
        "Die aktuelle Navigation sofort abbrechen, sobald der Charakter manuell bewegt wird.",
        "Annuler immédiatement la navigation en cours lorsque le personnage est déplacé manuellement.",
        "手動移動角色時，立刻取消目前正在進行的尋路任務。",
        "캐릭터를 직접 이동하면 진행 중인 경로 이동 작업을 즉시 취소합니다."
    );

    public string PathTolerance => Select
    (
        "默认终点容差",
        "Default destination tolerance",
        "到着判定の既定の許容距離",
        "Standard-Zieltoleranz",
        "Tolérance à destination par défaut",
        "預設終點容差",
        "기본 목적지 허용 거리"
    );

    public string PathToleranceHelp => Select
    (
        "当距离目标点不足该设定值时，视为已经到达目的地并结束寻路。",
        "When the distance to the target is less than this value, consider the destination reached and end navigation.",
        "目標地点までの距離が設定値より短くなると、到着したと判定してナビゲーションを終了します。",
        "Ist die Entfernung zum Ziel kleiner als dieser Wert, gilt das Ziel als erreicht und die Navigation endet.",
        "Lorsque la distance à la cible est inférieure à cette valeur, considérer la destination atteinte et terminer la navigation.",
        "當距離目標點不足該設定值時，視為已經到達目的地並結束尋路。",
        "목표 지점까지의 거리가 설정값보다 작아지면 목적지에 도착한 것으로 간주하고 경로 이동을 종료합니다."
    );

    public string HandlePlayerStuck => Select
    (
        "处理角色卡死",
        "Recover when the character is stuck",
        "キャラクターのスタックに対処",
        "Feststeckenden Charakter befreien",
        "Débloquer le personnage",
        "處理角色卡住",
        "캐릭터 끼임 해제"
    );

    public string HandlePlayerStuckHelp => Select
    (
        "寻路时，当检测到角色几乎未能有效移动一段时间后，自动尝试跳跃、朝着另一个方向移动和重新算路以脱困。",
        "During navigation, if the character makes almost no progress for a while, automatically try jumping, moving in another direction, and recalculating the path to get unstuck.",
        "ナビゲーション中、一定時間ほとんど移動できていないことを検出すると、ジャンプ、別方向への移動、経路の再計算で自動的に復帰を試みます。",
        "Kommt der Charakter während der Navigation eine Zeit lang kaum voran, automatisch durch Springen, Bewegung in eine andere Richtung und Neuberechnung des Pfads eine Befreiung versuchen.",
        "Pendant la navigation, si le personnage ne progresse presque plus pendant un certain temps, essayer automatiquement de sauter, de changer de direction et de recalculer le chemin pour le débloquer.",
        "尋路時，當偵測到角色一段時間內幾乎未能有效移動後，自動嘗試跳躍、朝另一個方向移動和重新計算路徑以脫困。",
        "경로 이동 중 일정 시간 동안 캐릭터가 거의 이동하지 못하면 점프, 다른 방향으로 이동, 경로 재계산을 자동으로 시도하여 끼임을 해제합니다."
    );

    public string UnstuckDetectionSeconds => Select
    (
        "卡死判定时长（秒）",
        "Stuck detection time (seconds)",
        "スタック判定時間（秒）",
        "Stillstandserkennung (Sekunden)",
        "Délai de détection du blocage (secondes)",
        "卡住判定時長（秒）",
        "끼임 감지 시간 (초)"
    );

    public string UnstuckDetectionSecondsHelp => Select
    (
        "当角色在设定时间内都未能有效移动，认定角色卡死。",
        "Consider the character stuck if it makes no meaningful movement for this duration.",
        "設定した時間の間、キャラクターがほとんど移動できない場合にスタックと判定します。",
        "Den Charakter als feststeckend einstufen, wenn er sich für diese Dauer nicht nennenswert bewegt.",
        "Considérer le personnage comme bloqué s’il ne se déplace pas de manière significative pendant cette durée.",
        "當角色在設定時間內都未能有效移動，判定角色卡住。",
        "설정한 시간 동안 캐릭터가 유의미하게 이동하지 못하면 끼임 상태로 판단합니다."
    );

    public string Ready => Select("就绪", "Ready", "準備完了", "Bereit", "Prêt", "就緒", "준비됨");

    public string NotReady => Select("未就绪", "Not ready", "未準備", "Nicht bereit", "Non prêt", "未就緒", "준비 안 됨");

    public string Building => Select("构建中", "Building", "構築中", "Erstellt", "Génération", "建置中", "생성 중");

    public string GroundLabel => Select("地面", "Ground", "地上", "Boden", "Sol", "地面", "지상");

    public string FlightLabel => Select("飞行", "Flight", "飛行", "Flug", "Vol", "飛行", "비행");

    public string Queries => Select("算路", "Queries", "経路探索", "Abfragen", "Requêtes", "算路", "경로 요청");

    public string Planning => Select("算路中", "Planning", "経路探索中", "Planung", "Calcul", "算路中", "탐색 중");

    public string Moving => Select("移动中", "Moving", "移動中", "In Bewegung", "En mouvement", "移動中", "이동 중");

    public string Paused => Select("已暂停", "Paused", "一時停止", "Pausiert", "En pause", "已暫停", "일시정지");

    public string WaypointsRemaining => Select("剩余航点", "Waypoints", "残り経由点", "Wegpunkte", "Points restants", "剩餘航點", "남은 경유지");

    public string ZoneLabel => Select("区域", "Zone", "エリア", "Gebiet", "Zone", "區域", "지역");

    public string UnknownZone => Select("未知区域", "Unknown Zone", "不明なエリア", "Unbekanntes Gebiet", "Zone inconnue", "未知區域", "알 수 없는 지역");

    public string LeftClickHint => Select("左键", "Left-click", "左クリック", "Linksklick", "Clic gauche", "左鍵", "왼쪽 클릭");

    public string RightClickHint => Select("右键", "Right-click", "右クリック", "Rechtsklick", "Clic droit", "右鍵", "오른쪽 클릭");

    public string CommandHelp => Select
    (
        """
        /nx 或 /navex：打开或关闭主设置窗口；以下子命令均支持这两个命令名。
        /nx debug：打开或关闭开发者调试台。
        /nx editor：打开或关闭区域自定义编辑器。
        /nx help：在聊天栏显示此帮助信息。
        /nx mesh reload：重新加载当前区域的导航数据，优先使用缓存。
        /nx mesh rebuild：重新构建当前区域的导航数据，不使用缓存。
        /nx move <X> <Y> <Z> [fly] [tol=<米>]：寻路移动到指定世界坐标。
        /nx move flag [fly] [tol=<米>]：寻路移动到地图标点。
        /nx move target [fly] [tol=<米>]：寻路移动到当前目标。
        /nx move focus [fly] [tol=<米>]：寻路移动到焦点目标。
        /nx move stop：停止当前移动并清空路径。
        /nx move pause：暂停当前移动。
        /nx move resume：恢复当前移动。
        选项 fly 与 tol=<米> 均可省略且顺序无关；坐标按 X、Y、Z 顺序填写（Y 为高度），小数使用英文句点。
        """,
        """
        /nx or /navex: Toggle the settings window. Both command names support all subcommands below.
        /nx debug: Toggle the developer debug console.
        /nx editor: Toggle the zone customization editor.
        /nx help: Print this help message in chat.
        /nx mesh reload: Reload navigation data for the current zone, using the cache when available.
        /nx mesh rebuild: Rebuild navigation data for the current zone without using the cache.
        /nx move <X> <Y> <Z> [fly] [tol=<meters>]: Navigate to the specified world coordinates.
        /nx move flag [fly] [tol=<meters>]: Navigate to the map flag.
        /nx move target [fly] [tol=<meters>]: Navigate to the current target.
        /nx move focus [fly] [tol=<meters>]: Navigate to the focus target.
        /nx move stop: Stop the current movement and clear the path.
        /nx move pause: Pause the current movement.
        /nx move resume: Resume the current movement.
        Both fly and tol=<meters> are optional and order-independent. Enter coordinates in X, Y, Z order (Y is height) using a period as the decimal separator.
        """,
        """
        /nx または /navex：設定ウィンドウを開閉します。以下のサブコマンドはどちらのコマンド名でも使用できます。
        /nx debug：開発者デバッグウィンドウを開閉します。
        /nx editor：エリア編集ウィンドウを開閉します。
        /nx help：このヘルプをチャット欄に表示します。
        /nx mesh reload：現在のエリアのナビゲーションデータを、キャッシュがあれば使用して再読み込みします。
        /nx mesh rebuild：キャッシュを使用せず、現在のエリアのナビゲーションデータを再構築します。
        /nx move <X> <Y> <Z> [fly] [tol=<m>]：指定したワールド座標まで移動します。
        /nx move flag [fly] [tol=<m>]：地図のフラッグまで移動します。
        /nx move target [fly] [tol=<m>]：現在のターゲットまで移動します。
        /nx move focus [fly] [tol=<m>]：フォーカスターゲットまで移動します。
        /nx move stop：現在の移動を停止し、経路をクリアします。
        /nx move pause：現在の移動を一時停止します。
        /nx move resume：現在の移動を再開します。
        fly と tol=<m> は省略可能で順序は問いません。座標は X、Y、Z の順（Y は高さ）で入力し、小数点には半角のピリオドを使用します。
        """,
        """
        /nx oder /navex: Einstellungsfenster öffnen oder schließen. Beide Befehlsnamen unterstützen alle folgenden Unterbefehle.
        /nx debug: Entwicklerkonsole öffnen oder schließen.
        /nx editor: Gebietseditor öffnen oder schließen.
        /nx help: Diese Hilfe im Chat anzeigen.
        /nx mesh reload: Navigationsdaten des aktuellen Gebiets neu laden und dabei den Cache verwenden, sofern vorhanden.
        /nx mesh rebuild: Navigationsdaten des aktuellen Gebiets ohne Cache neu erstellen.
        /nx move <X> <Y> <Z> [fly] [tol=<Meter>]: Zu den angegebenen Weltkoordinaten navigieren.
        /nx move flag [fly] [tol=<Meter>]: Zur Kartenmarkierung navigieren.
        /nx move target [fly] [tol=<Meter>]: Zum aktuellen Ziel navigieren.
        /nx move focus [fly] [tol=<Meter>]: Zum Fokusziel navigieren.
        /nx move stop: Die aktuelle Bewegung stoppen und den Pfad löschen.
        /nx move pause: Die aktuelle Bewegung pausieren.
        /nx move resume: Die aktuelle Bewegung fortsetzen.
        Sowohl fly als auch tol=<Meter> sind optional und in beliebiger Reihenfolge angebbar. Koordinaten in der Reihenfolge X, Y, Z (Y ist Höhe) mit Punkt als Dezimaltrennzeichen eingeben.
        """,
        """
        /nx ou /navex : ouvrir ou fermer la fenêtre des paramètres. Les deux noms acceptent toutes les sous-commandes suivantes.
        /nx debug : ouvrir ou fermer la console développeur.
        /nx editor : ouvrir ou fermer l’éditeur de zone.
        /nx help : afficher cette aide dans le chat.
        /nx mesh reload : recharger les données de navigation de la zone actuelle en utilisant le cache s’il est disponible.
        /nx mesh rebuild : régénérer les données de navigation de la zone actuelle sans utiliser le cache.
        /nx move <X> <Y> <Z> [fly] [tol=<mètres>] : naviguer vers les coordonnées du monde indiquées.
        /nx move flag [fly] [tol=<mètres>] : naviguer vers le drapeau sur la carte.
        /nx move target [fly] [tol=<mètres>] : naviguer vers la cible actuelle.
        /nx move focus [fly] [tol=<mètres>] : naviguer vers la cible focalisée.
        /nx move stop : arrêter le déplacement en cours et effacer le chemin.
        /nx move pause : mettre en pause le déplacement en cours.
        /nx move resume : reprendre le déplacement en cours.
        Les options fly et tol=<mètres> sont facultatives et indépendantes de l’ordre. Saisir les coordonnées dans l’ordre X, Y, Z (Y est la hauteur) avec un point comme séparateur décimal.
        """,
        """
        /nx 或 /navex：開啟或關閉主設定視窗；以下子命令均支援這兩個命令名稱。
        /nx debug：開啟或關閉開發者除錯台。
        /nx editor：開啟或關閉區域自訂編輯器。
        /nx help：在聊天欄顯示此說明資訊。
        /nx mesh reload：重新載入目前區域的導航資料，優先使用快取。
        /nx mesh rebuild：重新建置目前區域的導航資料，不使用快取。
        /nx move <X> <Y> <Z> [fly] [tol=<公尺>]：尋路移動到指定世界座標。
        /nx move flag [fly] [tol=<公尺>]：尋路移動到地圖旗標。
        /nx move target [fly] [tol=<公尺>]：尋路移動到目前目標。
        /nx move focus [fly] [tol=<公尺>]：尋路移動到焦點目標。
        /nx move stop：停止目前移動並清除路徑。
        /nx move pause：暫停目前移動。
        /nx move resume：恢復目前移動。
        選項 fly 與 tol=<公尺> 均可省略且順序無關；座標按 X、Y、Z 順序填寫（Y 為高度），小數使用半形句點。
        """,
        """
        /nx 또는 /navex: 설정 창을 열거나 닫습니다. 아래 하위 명령은 두 명령 이름 모두에서 사용할 수 있습니다.
        /nx debug: 개발자 디버그 창을 열거나 닫습니다.
        /nx editor: 지역 에디터 창을 열거나 닫습니다.
        /nx help: 이 도움말을 채팅창에 표시합니다.
        /nx mesh reload: 현재 지역의 탐색 데이터를 다시 로드하며, 캐시가 있으면 사용합니다.
        /nx mesh rebuild: 캐시를 사용하지 않고 현재 지역의 탐색 데이터를 다시 생성합니다.
        /nx move <X> <Y> <Z> [fly] [tol=<미터>]: 지정한 월드 좌표까지 이동합니다.
        /nx move flag [fly] [tol=<미터>]: 지도 깃발까지 이동합니다.
        /nx move target [fly] [tol=<미터>]: 현재 대상까지 이동합니다.
        /nx move focus [fly] [tol=<미터>]: 주시 대상까지 이동합니다.
        /nx move stop: 현재 이동을 중지하고 경로를 비웁니다.
        /nx move pause: 현재 이동을 일시 중지합니다.
        /nx move resume: 현재 이동을 재개합니다.
        fly 와 tol=<미터> 는 생략할 수 있으며 순서는 상관없습니다. 좌표는 X, Y, Z 순서(Y는 높이)로 입력하고 소수점은 마침표를 사용합니다.
        """
    );

    public string CommandUnknown => Select
    (
        "未知命令，输入 /nx help 查看可用用法。",
        "Unknown command. Use /nx help to view available commands.",
        "不明なコマンドです。/nx help で使い方を確認してください。",
        "Unbekannter Befehl. Nutze /nx help für verfügbare Befehle.",
        "Commande inconnue. Utilisez /nx help pour afficher les commandes disponibles.",
        "未知命令，輸入 /nx help 查看可用用法。",
        "알 수 없는 명령입니다. /nx help 로 사용법을 확인하세요."
    );

    public string CommandInvalidArguments => Select
    (
        "参数格式无效，输入 /nx help 查看可用用法。",
        "Invalid arguments. Use /nx help to view available commands.",
        "引数の形式が正しくありません。/nx help で使い方を確認してください。",
        "Ungültige Argumente. Nutze /nx help für verfügbare Befehle.",
        "Arguments invalides. Utilisez /nx help pour afficher les commandes disponibles.",
        "參數格式無效，輸入 /nx help 查看可用用法。",
        "인수 형식이 올바르지 않습니다. /nx help 로 사용법을 확인하세요."
    );

    public string CommandNoTarget => Select
    (
        "当前没有选中目标。",
        "No target is currently selected.",
        "現在ターゲットが選択されていません。",
        "Derzeit ist kein Ziel ausgewählt.",
        "Aucune cible n’est actuellement sélectionnée.",
        "目前沒有選取目標。",
        "현재 선택한 대상이 없습니다."
    );

    public string CommandNoFocusTarget => Select
    (
        "当前没有设置焦点目标。",
        "No focus target is currently set.",
        "現在フォーカスターゲットが設定されていません。",
        "Derzeit ist kein Fokusziel festgelegt.",
        "Aucune cible focalisée n’est actuellement définie.",
        "目前沒有設定焦點目標。",
        "현재 설정된 주시 대상이 없습니다."
    );

    public string CommandNoFlag => Select
    (
        "当前没有设置地图标点。",
        "No map flag is currently set.",
        "現在地図のフラッグが設定されていません。",
        "Derzeit ist keine Kartenmarkierung gesetzt.",
        "Aucun drapeau n’est actuellement placé sur la carte.",
        "目前沒有設定地圖旗標。",
        "현재 설정된 지도 깃발이 없습니다."
    );

    public string CommandFlagDifferentTerritory => Select
    (
        "当前地图标点不在所在区域。",
        "The map flag is in a different zone.",
        "地図のフラッグは現在のエリアにありません。",
        "Die Kartenmarkierung befindet sich in einem anderen Gebiet.",
        "Le drapeau de la carte se trouve dans une autre zone.",
        "目前地圖旗標不在所在區域。",
        "지도 깃발이 현재 지역에 있지 않습니다."
    );

    public string CommandFlagUnresolvable => Select
    (
        "无法在地图标点附近找到合理的导航坐标。",
        "Unable to resolve a valid world position near the map flag.",
        "地図のフラッグ付近に有効な座標を見つけられませんでした。",
        "In der Nähe der Kartenmarkierung konnte keine gültige Position gefunden werden.",
        "Impossible de trouver une position valide près du drapeau.",
        "無法在地圖旗標附近找到合理的導航座標。",
        "지도 깃발 근처에서 유효한 좌표를 찾을 수 없습니다."
    );

    public string CommandNavmeshNotReady => Select
    (
        "当前区域的导航数据尚未就绪。",
        "Navigation data for the current zone is not ready.",
        "現在のエリアのナビゲーションデータが準備できていません。",
        "Die Navigationsdaten für das aktuelle Gebiet sind noch nicht bereit.",
        "Les données de navigation de la zone actuelle ne sont pas prêtes.",
        "目前區域的導航資料尚未就緒。",
        "현재 지역의 탐색 데이터가 아직 준비되지 않았습니다."
    );

    public string FormatDTRClickAction
    (
        DTRClickAction action
    ) => action switch
    {
        DTRClickAction.ToggleMainWindow => Select("开关主窗口",     "Toggle window",  "ウィンドウ開閉",   "Fenster umschalten", "Basculer fenêtre", "開關主視窗", "창 열기/닫기"),
        DTRClickAction.TogglePause      => Select("暂停 / 继续移动", "Pause / Resume", "一時停止 / 再開", "Pause / Weiter",     "Pause / Reprendre", "暫停 / 繼續移動", "일시정지 / 재개"),
        DTRClickAction.StopMovement     => Select("停止移动",      "Stop movement",  "移動停止",      "Bewegung stoppen",   "Arrêter déplacement", "停止移動", "이동 중지"),
        DTRClickAction.ReloadNavmesh    => Select("重载导航缓存",    "Reload navmesh", "ナビ再読込",     "Navmesh neu laden",  "Recharger navigation", "重載導航快取", "탐색 다시 로드"),
        DTRClickAction.MoveToFlag => Select
            ("寻路移动到地图标点", "Navigate to map flag", "地図のフラッグへ移動", "Zur Kartenmarkierung", "Naviguer vers le drapeau", "尋路移動到地圖旗標", "지도 깃발로 이동"),
        _ => Select("无动作", "None", "なし", "Keine", "Aucune", "無動作", "없음")
    };

    private string Select
    (
        string chineseSimplified,
        string english,
        string japanese,
        string german,
        string french,
        string chineseTraditional,
        string korean
    ) => language switch
    {
        Language.ChineseSimplified                                 => chineseSimplified,
        Language.None or Language.English                          => english,
        Language.Japanese                                          => japanese,
        Language.German                                            => german,
        Language.French                                            => french,
        Language.ChineseTraditional or Language.TraditionalChinese => chineseTraditional,
        Language.Korean                                            => korean,
        _                                                          => english
    };
}
