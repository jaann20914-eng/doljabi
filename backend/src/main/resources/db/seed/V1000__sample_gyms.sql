-- 로컬 개발용 샘플 데이터 (local 프로필에서만 적재). 실제 암장·정답지는 DATA 파트가 준다.
INSERT INTO gym (id, name, address, latitude, longitude) VALUES
    (1, '더클라임 강남', '서울 강남구 테헤란로 ...', 37.500812, 127.036590),
    (2, '더클라임 신림', '서울 관악구 신림로 ...', 37.484500, 126.929500);
SELECT setval('gym_id_seq', 2);

INSERT INTO gym_color_grade (id, gym_id, color_name, color_hex, v_grade, sort_order) VALUES
    (1, 1, '노랑', '#FDD835', 0, 1),
    (2, 1, '주황', '#FB8C00', 1, 2),
    (3, 1, '초록', '#43A047', 2, 3),
    (4, 1, '파랑', '#1E88E5', 3, 4),
    (5, 1, '빨강', '#E53935', 4, 5),
    (6, 2, '노랑', '#FDD835', 0, 1),
    (7, 2, '빨강', '#E53935', 3, 2);
SELECT setval('gym_color_grade_id_seq', 7);

INSERT INTO problem (id, gym_id, color_grade_id, name, wall_section) VALUES
    (1, 1, 5, 'A벽 3번', 'A벽'),
    (2, 1, 5, 'B벽 1번', 'B벽'),
    (3, 1, 4, 'A벽 1번', 'A벽');
SELECT setval('problem_id_seq', 3);

INSERT INTO route_answer (problem_id, steps, step_count, version) VALUES
    (1, '[{"order":1,"limb":"LEFT_HAND","hold":{"x":0.31,"y":0.92},"direction":"11시","note":"스타트"},{"order":2,"limb":"RIGHT_HAND","hold":{"x":0.45,"y":0.80},"direction":"1시","note":null}]', 2, 1);
